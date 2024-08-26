from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="rt_hmp_utils",
                executable="pose_publisher",
                name="h36m_pose_publisher",
                output="screen",
                parameters=[
                    {"output_topic": "pose"},
                    {"framerate": 25},
                    {"resample": True},
                    {"dataset": "h36m"},
                    {"dataset_path": "~/datasets/h3.6m/dataset"},
                ],
            )
        ]
    )
