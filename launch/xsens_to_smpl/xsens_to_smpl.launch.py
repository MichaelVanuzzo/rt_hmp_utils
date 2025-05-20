from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():

    xsens_package_directory = get_package_share_directory("rt_hmp_utils")
    mvn2smpl_mapping_file_path = os.path.join(xsens_package_directory, "config", "mvn2smpl_mapping.yaml")

    return LaunchDescription(
        [
            Node(
                package="rt_hmp_utils",
                executable="xsens_to_smpl",
                name="xsens_to_smpl",
                output="screen",
                parameters=[
                    {"input_mvn_skeleton_topic": "/pose_estimation/xsens/mvn/suit0/skeleton"},
                    {"output_human_pose_topic": "/xsens2smpl/human_pose"},
                    {"output_smpl_skeleton_topic": "/xsens2smpl/smpl_skeleton"},
                    {"skeleton_id": -1},
                    {"publish_smpl_skeleton_tfs": True},
                    {"mvn2smpl_mapping_file_path": mvn2smpl_mapping_file_path},
                ],
            )
        ]
    )
