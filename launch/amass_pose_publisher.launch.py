from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="rt_hmp_utils",
                executable="pose_publisher",
                name="amass_pose_publisher",
                output="screen",
                parameters=[
                    {"output_topic": "pose"},
                    {"framerate": 25},
                    {"resample": True},
                    {"dataset": "amass"},
                    {"dataset_path": "~/datasets/AMASS_H"},
                ],
            )
        ]
    )
