from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="rt_hmp_utils",
                executable="pose_processor",
                name="pvred_amass_pose_processor",
                output="screen",
                parameters=[
                    {"processor_framerate": 10},
                    {"hmp_model": "PVRED"},
                    {
                        "config_file": "~/rt_ws/src/rt_hmp_utils/resource/model_config/PVRED/config_amass_25.yaml"
                    },
                    {"save_prediction": 75},
                    {
                        "save_prediction_path": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/visualize"
                    },
                ],
            )
        ]
    )
