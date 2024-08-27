from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="rt_hmp_utils",
                executable="xsens_to_smpl",
                name="xsens_to_smpl",
                output="screen",
                parameters=[
                    {"input_joint_angles_topic": "/xsens/mvn/suit0/joint_angles"},
                    {"input_skeleton_topic": "/hiros/xsens/mvn/skeleton"},
                    {"output_topic": "pose"},
                ],
            )
        ]
    )
