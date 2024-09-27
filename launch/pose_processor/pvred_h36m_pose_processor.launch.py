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
                    {"input_topic": "pose"},
                    {"output_topic": "skeleton_group"},
                    {"processor_framerate": 3},
                    {"model_input_framerate": 25},
                    {"max_input_framerate": 150},
                    {"resample_tolerance": 5.0},
                    {"hmp_model": "PVRED"},
                    {
                        "config_file": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/hmp_models/PVRED/real_time/config_h36m.yaml"
                    },
                    {"output_scale_factor": 0.001},
                    {"skeleton_offset": [0.3, 0.0, 0.0]},
                    {"fixed_offset": [0.0, 1.0, 0.0]},
                    {"ignore_output_trans": True},
                    {"apply_root_rotation": False},
                    {"axis_order": "yzx"},
                    {"indices_to_publish": [-999]},
                    {"save_prediction": 75},
                    {
                        "save_prediction_path": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/visualize"
                    },
                    {"stats_path": "~/rt_ws/src/rt_hmp_utils/rt_hmp_utils/stats"},
                ],
            )
        ]
    )
