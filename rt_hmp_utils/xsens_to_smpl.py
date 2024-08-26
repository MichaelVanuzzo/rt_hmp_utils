# This Python file uses the following encoding: utf-8

import os
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor as PD
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from geometry_msgs.msg import Point
from rt_hmp_interfaces.msg import HumanPose
from xsens_mvn_driver.msg import JointAngle, JointAngles
from hiros_skeleton_msgs.msg import StampedSkeleton, Marker

from .xsens_converter.converter.xsens import Xsens

# enable colorized output for ROS2
os.environ["RCUTILS_COLORIZED_OUTPUT"] = "1"


class XSensToSmpl(Node):
    """
    ROS2 node to convert XSens joint angles to smpl format and publish them as HumanPose messages.
    """

    def __init__(self):
        super().__init__("xsens_to_smpl")
        self.get_logger().info(f"Node xsens_to_smpl started")

        # declare parameters
        self.declare_parameters(
            namespace="",
            parameters=[
                (
                    "input_joint_angles_topic",
                    "",
                    PD(
                        description="joint angles topic of XSens MVN suit",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (
                    "input_skeleton_topic",
                    "",
                    PD(
                        description="skeleton topic (used to get translation)",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (
                    "output_topic",
                    "pose",
                    PD(
                        description="output topic for HumanPose messages",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
            ],
        )

        # create quality of service profile
        qos_profile = QoSProfile(
            history=QoSHistoryPolicy.KEEP_ALL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )

        # create subscription to joint_angles topic
        self.joint_angles_sub = self.create_subscription(
            msg_type=JointAngles,
            topic=self.get_parameter("input_joint_angles_topic").value,
            callback=self.joint_angles_callback,
            qos_profile=qos_profile,
        )

        # create subscription to skeleton topic
        self.skeleton_sub = self.create_subscription(
            msg_type=StampedSkeleton,
            topic=self.get_parameter("input_skeleton_topic").value,
            callback=self.skeleton_callback,
            qos_profile=qos_profile,
        )

        # create publisher
        self.publisher = self.create_publisher(
            msg_type=HumanPose,
            topic=self.get_parameter("output_topic").value,
            qos_profile=QoSProfile(depth=10),
        )

        # initialize variables
        self.trans = [0.0, 0.0, 0.0]

        # log initialization complete
        self.get_logger().info(f"Initialization complete.")

    def joint_angles_callback(self, msg: JointAngles):
        """
        Callback function to process joint angles message from XSens MVN suit and publish HumanPose message.
        """

        # read joint angles from message
        joint_group = Xsens.JointAnglesGroup()
        for joint in msg.joint_angles:
            joint: JointAngle
            joint_angle = Xsens.JointAngle(
                fe=joint.fe,
                abd=joint.abd,
                ier=joint.ier,
                joint_name=joint.name,
            )
            joint_group.add_joint_angle(joint_angle)

        # convert joint group to axis-angle representation
        joints_aa = joint_group.to_aa()

        # create HumanPose message
        pose_msg = HumanPose()
        pose_msg.header.stamp = (
            self.get_clock().now().to_msg()
        )  # NOTE: which time to use?
        pose_msg.body_model_type = "smpl"
        pose_msg.trans.x, pose_msg.trans.y, pose_msg.trans.z = self.trans
        pose_msg.num_joints = joints_aa.shape[0]
        pose_msg.rots = joints_aa.flatten().tolist()

        # publish HumanPose message
        self.publisher.publish(pose_msg)

    def skeleton_callback(self, msg: StampedSkeleton):
        """
        Callback function to process skeleton message from k4a and update translation.
        """

        # get position of first marker
        marker: Marker = msg.markers[0]
        pos: Point = marker.center.pose.position
        # update translation
        self.trans = [pos.x, pos.y, pos.z]


def main():
    """
    Main function to start the xsens_to_smpl node.
    """

    rclpy.init()
    node = XSensToSmpl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print(f"\rNode xsens_to_smpl stopped", flush=True)
