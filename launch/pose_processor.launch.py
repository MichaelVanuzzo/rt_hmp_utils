from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="rt_hmp_utils",
                executable="pose_processor",
                name="pose_processor",
                output="screen",
                parameters=[
                    {"past_frames": 50},
                    {"prediction_frames": 25},
                    # {"hmp_model": "ZERO"},
                    # {"hmp_model": "PVRED"},
                    {"hmp_model": "HRI"},
                    {"config_file_dmgnn": ""},
                    {"checkpoint_dmgnn": ""},
                    {
                        # "config_file_hri": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/model_config/HRI/config_h36m.yaml"
                        "config_file_hri": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/model_config/HRI/config_amass.yaml"
                    },
                    {
                        # "checkpoint_hri": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/hmp_models/HRI/checkpoint/pretrained/h36m_ang_in50_out10_dctn20/ckpt_best.pth.tar"
                        "checkpoint_hri": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/hmp_models/HRI/checkpoint/pretrained/amass_3d_in50_out25_dctn30/ckpt_best.pth.tar"
                    },
                    {
                        "config_file_pvred": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/model_config/PVRED/config_h36m.yaml"
                        # "config_file_pvred": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/model_config/PVRED/config_amass_25.yaml"
                    },
                    {
                        "checkpoint_pvred": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/model_config/PVRED/2023_10_16_16_59_55_h36m_epoch_4200_err_08713835.pt"
                        # "checkpoint_pvred": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/model_config/PVRED/2023_10_13_13_14_27_amass_log-file_log_amass_25_epoch_1135_err_14725773.pt"
                    },
                    {"save_prediction": 75},
                    {
                        "save_prediction_path": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/visualize"
                    },
                ],
            )
        ]
    )
