from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="rt_hmp_utils",
                executable="pose_publisher",
                name="pose_publisher",
                output="screen",
                parameters=[
                    {"framerate": 25},
                    {"dataset": "h36m"},
                    {"dataset_path": "~/datasets/"},
                ],
            )
        ]
    )
