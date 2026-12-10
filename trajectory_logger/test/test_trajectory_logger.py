import math
import unittest

from trajectory_logger.trajectory_logger import (
    Pose3,
    RigidTransform,
    StampedPose,
    TimestampAlignmentError,
    compose_transforms,
    interpolate_pose_at,
    interpolate_transform_at,
    inverse_transform,
    transform_pose,
    world_to_odom_pose,
    world_to_odom_transform,
)


def yaw_quaternion(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


class GroundTruthTransformTests(unittest.TestCase):
    def test_translation_only(self):
        world_to_odom = RigidTransform((2.0, -3.0, 1.0), (0.0, 0.0, 0.0, 1.0))
        result = transform_pose(world_to_odom, Pose3((1.0, 2.0, 3.0), (0, 0, 0, 1)))
        self.assertEqual(result.position, (3.0, -1.0, 4.0))

    def test_rotation_only(self):
        world_to_odom = RigidTransform((0.0, 0.0, 0.0), yaw_quaternion(math.pi / 2.0))
        result = transform_pose(world_to_odom, Pose3((1.0, 0.0, 0.0), (0, 0, 0, 1)))
        self.assertAlmostEqual(result.position[0], 0.0, places=12)
        self.assertAlmostEqual(result.position[1], 1.0, places=12)

    def test_translation_and_rotation(self):
        world_to_odom = RigidTransform((2.0, 3.0, 0.0), yaw_quaternion(math.pi / 2.0))
        result = transform_pose(world_to_odom, Pose3((1.0, 0.0, 0.0), (0, 0, 0, 1)))
        self.assertAlmostEqual(result.position[0], 2.0, places=12)
        self.assertAlmostEqual(result.position[1], 4.0, places=12)

    def test_inverse_transform_consistency(self):
        transform = RigidTransform((2.3, -1.1, 0.4), yaw_quaternion(-0.7))
        pose = Pose3((4.0, 2.0, 0.8), yaw_quaternion(0.3))
        restored = transform_pose(inverse_transform(transform), transform_pose(transform, pose))
        for actual, expected in zip(restored.position, pose.position):
            self.assertAlmostEqual(actual, expected, places=12)
        self.assertAlmostEqual(
            abs(sum(a * b for a, b in zip(restored.orientation, pose.orientation))),
            1.0,
            places=12,
        )

    def test_world_base_and_odom_base_relation(self):
        world_base = Pose3((5.0, 4.0, 0.0), yaw_quaternion(1.2))
        odom_base = Pose3((1.0, 2.0, 0.0), yaw_quaternion(0.2))
        world_from_odom = world_to_odom_transform(world_base, odom_base)
        world_point = Pose3((5.0, 5.0, 0.0), (0, 0, 0, 1))
        converted = world_to_odom_pose(world_from_odom, world_point)
        self.assertAlmostEqual(converted.position[0], 1.0 + math.sin(1.0), places=12)
        self.assertAlmostEqual(converted.position[1], 2.0 + math.cos(1.0), places=12)

    def test_world_human_position_uses_inverse_transform(self):
        world_base = Pose3((2.0, 3.0, 0.0), yaw_quaternion(math.pi / 2.0))
        odom_base = Pose3((0.0, 0.0, 0.0), yaw_quaternion(0.0))
        world_from_odom = world_to_odom_transform(world_base, odom_base)
        human_world = Pose3((2.0, 4.0, 0.0), (0, 0, 0, 1))
        human_odom = world_to_odom_pose(world_from_odom, human_world)
        self.assertAlmostEqual(human_odom.position[0], 1.0, places=12)
        self.assertAlmostEqual(human_odom.position[1], 0.0, places=12)

    def test_orientation_is_composed(self):
        transform = RigidTransform((0.0, 0.0, 0.0), yaw_quaternion(math.pi / 2.0))
        pose = Pose3((0.0, 0.0, 0.0), yaw_quaternion(math.pi / 4.0))
        result = transform_pose(transform, pose)
        expected = yaw_quaternion(3.0 * math.pi / 4.0)
        self.assertAlmostEqual(abs(sum(a * b for a, b in zip(result.orientation, expected))), 1.0)

    def test_transform_composition(self):
        first = RigidTransform((1.0, 0.0, 0.0), yaw_quaternion(math.pi / 2.0))
        second = RigidTransform((1.0, 0.0, 0.0), yaw_quaternion(0.0))
        result = compose_transforms(first, second)
        self.assertAlmostEqual(result.translation[0], 1.0)
        self.assertAlmostEqual(result.translation[1], 1.0)

    def test_odometry_interpolation_at_source_stamp(self):
        samples = [
            StampedPose(1.0, Pose3((0, 0, 0), yaw_quaternion(0))),
            StampedPose(1.1, Pose3((2, 0, 0), yaw_quaternion(math.pi / 2))),
        ]
        pose, error = interpolate_pose_at(samples, 1.05, 0.06)
        self.assertEqual(pose.position, (1.0, 0.0, 0.0))
        self.assertAlmostEqual(error, 0.05)
        self.assertAlmostEqual(
            abs(sum(a * b for a, b in zip(pose.orientation, yaw_quaternion(math.pi / 4)))),
            1.0,
        )

    def test_timestamp_mismatch_outside_tolerance_rejected(self):
        samples = [
            StampedPose(1.0, Pose3((0, 0, 0), (0, 0, 0, 1))),
            StampedPose(1.1, Pose3((1, 0, 0), (0, 0, 0, 1))),
        ]
        with self.assertRaises(TimestampAlignmentError):
            interpolate_pose_at(samples, 1.02, 0.01)

    def test_missing_transform_rejected(self):
        with self.assertRaisesRegex(ValueError, "valid transform is required"):
            transform_pose(None, Pose3((0, 0, 0), (0, 0, 0, 1)))

    def test_missing_odometry_bracket_rejected(self):
        with self.assertRaisesRegex(TimestampAlignmentError, "No odometry samples"):
            interpolate_pose_at([], 1.0, 0.05)
        with self.assertRaisesRegex(TimestampAlignmentError, "No odometry samples bracket"):
            interpolate_pose_at(
                [StampedPose(1.0, Pose3((0, 0, 0), (0, 0, 0, 1)))],
                1.02,
                0.05,
            )

    def test_transform_timestamp_bracket_within_tolerance(self):
        first = RigidTransform((0.0, 0.0, 0.0), yaw_quaternion(0.0))
        second = RigidTransform((2.0, 0.0, 0.0), yaw_quaternion(math.pi / 2))
        transform, bracket_error, odom_error = interpolate_transform_at(
            [(1.0, first, 0.01), (1.1, second, 0.02)], 1.05, 0.06
        )
        self.assertAlmostEqual(transform.translation[0], 1.0)
        self.assertAlmostEqual(
            abs(
                sum(
                    a * b
                    for a, b in zip(transform.rotation, yaw_quaternion(math.pi / 4))
                )
            ),
            1.0,
        )
        self.assertAlmostEqual(bracket_error, 0.05)
        self.assertAlmostEqual(odom_error, 0.02)

    def test_transform_timestamp_bracket_outside_tolerance_rejected(self):
        transform = RigidTransform((0.0, 0.0, 0.0), (0, 0, 0, 1))
        with self.assertRaisesRegex(TimestampAlignmentError, "exceed synchronization"):
            interpolate_transform_at(
                [(1.0, transform, 0.0), (1.1, transform, 0.0)], 1.02, 0.01
            )

    def test_transform_timestamp_match_rejects_bad_odom_sync(self):
        transform = RigidTransform((0.0, 0.0, 0.0), (0, 0, 0, 1))
        with self.assertRaisesRegex(TimestampAlignmentError, "odometry match"):
            interpolate_transform_at([(1.0, transform, 0.06)], 1.0, 0.05)

    def test_missing_transform_samples_rejected(self):
        with self.assertRaisesRegex(TimestampAlignmentError, "No transform samples"):
            interpolate_transform_at([], 1.0, 0.05)


if __name__ == "__main__":
    unittest.main()
