from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="rt_hmp_utils",
                executable="pose_processor",
                name="hri_amass_pose_processor",
                output="screen",
                parameters=[
                    {"past_frames": 50},
                    {"prediction_frames": 25},
                    {"hmp_model": "HRI"},
                    {
                        "config_file": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/model_config/HRI/config_amass.yaml"
                    },
                    {
                        "checkpoint": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/hmp_models/HRI/checkpoint/pretrained/amass_3d_in50_out25_dctn30/ckpt_best.pth.tar"
                    },
                    {"save_prediction": 75},
                    {
                        "save_prediction_path": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/visualize"
                    },
                ],
            )
        ]
    )
