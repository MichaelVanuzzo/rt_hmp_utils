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
                    {"past_frames": 50},
                    {"prediction_frames": 25},
                    {"hmp_model": "PVRED"},
                    {
                        "config_file": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/model_config/PVRED/config_amass_25.yaml"
                    },
                    {
                        "checkpoint": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/model_config/PVRED/2023_10_13_13_14_27_amass_log-file_log_amass_25_epoch_1135_err_14725773.pt"
                    },
                    {"save_prediction": 75},
                    {
                        "save_prediction_path": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/visualize"
                    },
                ],
            )
        ]
    )
