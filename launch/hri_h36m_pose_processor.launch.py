from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="rt_hmp_utils",
                executable="pose_processor",
                name="hri_h36m_pose_processor",
                output="screen",
                parameters=[
                    {"past_frames": 50},
                    {"prediction_frames": 25},
                    {"hmp_model": "HRI"},
                    {
                        "config_file": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/model_config/HRI/config_h36m.yaml"
                    },
                    {
                        "checkpoint": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/hmp_models/HRI/checkpoint/pretrained/h36m_ang_in50_out10_dctn20/ckpt_best.pth.tar"
                    },
                    {"save_prediction": 75},
                    {
                        "save_prediction_path": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/visualize"
                    },
                ],
            )
        ]
    )
