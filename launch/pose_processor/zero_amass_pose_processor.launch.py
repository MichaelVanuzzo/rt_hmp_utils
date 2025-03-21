from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():

    ws_name = "experiment_rt_ws"

    return LaunchDescription(
        [
            Node(
                package="rt_hmp_utils",
                executable="pose_processor",
                name="zero_amass_pose_processor",
                output="screen",
                parameters=[
                    {"human_pose_input_topic": "/human_pose"},
                    {"predicted_skeletons_output_topic": "/predictions/skeleton_group"},
                    {"predicted_human_pose_sequence_output_topic": "/predictions/human_pose_sequence"},
                    {"publish_skeletons_tfs": False},
                    {"starting_predicted_skeletons_id": 1000},
                    {"publish_current_pose": True},
                    {"processor_framerate": 25},
                    {"max_input_framerate": 150},
                    {"resample_tolerance_percentage": 1.0},
                    {"hmp_model": "ZERO"},
                    {"hmp_model_config_file_path": f"~/{ws_name}/src/rt_hmp_utils/rt_hmp_utils/hmp_models/ZERO/config_amass.yaml"},
                    {"apply_root_trans": True},
                    {"apply_root_rotation": True},
                    # {"indices_to_publish": []},
                ],
            )
        ]
    )
