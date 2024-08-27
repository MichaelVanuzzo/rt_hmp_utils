# This Python file uses the following encoding: utf-8

import os
import numpy as np
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor as PD
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import Point, TransformStamped, Transform
from rt_hmp_interfaces.msg import HumanPose
from xsens_mvn_driver.msg import JointAngle, JointAngles
from hiros_skeleton_msgs.msg import StampedSkeleton, Marker

from hmp_utils import RotConverter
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

        # create subscription to tf topic
        self.skeleton_sub = self.create_subscription(
            msg_type=TFMessage,
            topic="tf_static",
            callback=self.tf_callback,
            qos_profile=qos_profile,
        )

        # create publisher
        self.publisher = self.create_publisher(
            msg_type=HumanPose,
            topic=self.get_parameter("output_topic").value,
            qos_profile=QoSProfile(depth=10),
        )

        # initialize variables
        self.trans = np.zeros(3)
        self.tf = np.eye(4)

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
        Callback function to process skeleton message from xsens and update translation.
        This function gets the position of the first marker in the xsens reference frame and transforms it to the world reference frame.
        """

        # get position of first marker in the xsens reference frame
        marker: Marker = msg.markers[0]
        xsens_pos: Point = marker.center.pose.position

        # create array in homogeneous coordinates (x, y, z, 1)
        hom_pos = np.array([xsens_pos.x, xsens_pos.y, xsens_pos.z, 1])

        # transform position to world reference frame
        world_pos = np.dot(self.tf, hom_pos)

        # update translation
        self.trans[:] = world_pos[:3]

    def tf_callback(self, msg: TFMessage):
        """
        Callback function to process tf messages and update tf variable.
        This function is used to get the transformation from world to xsens.
        """

        for tf_stamp in msg.transforms:
            tf_stamp: TransformStamped
            # check if child_frame_id and frame_id are correct
            if (
                tf_stamp.child_frame_id != "xsens"
                or tf_stamp.header.frame_id != "world"
            ):
                continue

            # get the tf
            tf: Transform = tf_stamp.transform
            tf_translation = [
                tf.translation.x,
                tf.translation.y,
                tf.translation.z,
            ]
            tf_rotation = [
                tf.rotation.x,
                tf.rotation.y,
                tf.rotation.z,
                tf.rotation.w,
            ]

            # convert quaternion to rotation matrix
            tf_rot_mat = RotConverter.aa2rotmat(RotConverter.quat2aa(tf_rotation))

            # update saved tf
            self.tf[:3, :3] = tf_rot_mat
            self.tf[:3, 3] = tf_translation

            # exit when tf is found
            return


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
