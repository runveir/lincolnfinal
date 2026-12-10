from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            Node(
                package="trajectory_logger",
                executable="trajectory_logger",
                name="trajectory_logger",
                output="screen",
                parameters=[
                    {
                        "use_sim_time": True,
                        "robot_model_name": "tiago_lite",
                        "robot_base_frame": "base_footprint",
                        "world_frame": "world",
                        "odom_frame": "odom",
                        "sync_tolerance_sec": 0.05,
                    }
                ],
            )
        ]
    )
