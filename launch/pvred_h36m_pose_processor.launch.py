from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="rt_hmp_utils",
                executable="pose_processor",
                name="pvred_h36m_pose_processor",
                output="screen",
                parameters=[
                    {"past_frames": 50},
                    {"prediction_frames": 25},
                    {"hmp_model": "PVRED"},
                    {
                        "config_file": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/model_config/PVRED/config_h36m.yaml"
                    },
                    {
                        "checkpoint": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/model_config/PVRED/2023_10_16_16_59_55_h36m_epoch_4200_err_08713835.pt"
                    },
                    {"save_prediction": 75},
                    {
                        "save_prediction_path": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/visualize"
                    },
                ],
            )
        ]
    )
