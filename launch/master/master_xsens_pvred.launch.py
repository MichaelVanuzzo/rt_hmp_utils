from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():

    ld = LaunchDescription()

    launch_files = [
        ("rt_hmp_utils", "pvred_amass_pose_processor.launch.py"),
        ("rt_hmp_utils", "xsens_to_smpl.launch.py"),
        ("hiros_skeleton_group_visualizer", "launch/default.launch.py"),
        ("anticipation_launch", "launch/bag_play.launch.py"),
    ]

    for package, launch_file in launch_files:
        ld.add_action(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    [PathJoinSubstitution([FindPackageShare(package), launch_file])]
                )
            )
        )

    return ld
