from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="rt_hmp_utils",
                executable="pose_processor",
                name="zero_velocity_pose_processor",
                output="screen",
                parameters=[
                    {"past_frames": 50},
                    {"prediction_frames": 25},
                    {"hmp_model": "ZERO"},
                    {"config_file": ""},
                    {"checkpoint": ""},
                    {"save_prediction": 75},
                    {
                        "save_prediction_path": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/visualize"
                    },
                ],
            )
        ]
    )
