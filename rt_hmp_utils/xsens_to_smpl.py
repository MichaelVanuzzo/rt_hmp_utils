# This Python file uses the following encoding: utf-8

import os
import numpy as np
from typing import Union
import rclpy
from rclpy.time import Time
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor as PD
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from geometry_msgs.msg import Point, TransformStamped, Vector3, Quaternion
from rt_hmp_interfaces.msg import HumanPose
from xsens_mvn_driver.msg import JointAngle, JointAngles
from hiros_skeleton_msgs.msg import StampedSkeleton, Marker, Link

from hmp_utils import RotConverter, SmplConstants, InverseKinematics, TfUtils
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

        # # create subscription to joint_angles topic
        # self.joint_angles_sub = self.create_subscription(
        #     msg_type=JointAngles,
        #     topic=self.get_parameter("input_joint_angles_topic").value,
        #     callback=self.joint_angles_callback,
        #     qos_profile=qos_profile,
        # )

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

        # tf variables
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_target_frame = "world"
        self.tf_source_frame = "xsens"

        # initialize inverse kinematics
        self.ik = InverseKinematics(SmplConstants.OFFSETS, SmplConstants.PARENTS)
        self.ik.set_body_model_type(SmplConstants.BODY_MODEL_TYPE)

        # initialize variables
        self.trans = np.zeros(3)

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
        pose_msg = self.create_human_pose_msg(self.trans.squeeze(), joints_aa)

        # publish HumanPose message
        self.publisher.publish(pose_msg)

    def skeleton_callback(self, msg: StampedSkeleton):
        """
        Callback function to process skeleton message from xsens and update translation.
        It also publishes a HumanPose message with the joints computed via inverse kinematics.
        """

        # get position of the pelvis marker in the world reference frame
        self.trans = self.get_marker_trans(marker=msg.markers[0])

        # subtract the smpl pelvis offset to make the pelvis coincide with the StampedSkeleton's
        self.trans -= SmplConstants.OFFSETS[0]

        # get joints using inverse kinematic from markers position
        smpl_joints = self.get_joints_with_ik(msg)

        # get orientation of the first link and save it in the pelvis joint (not computed from ik)
        smpl_joints[0] = self.get_link_rot(
            link=msg.links[0], euler_correction=[90, 0, 180]
        )

        # create HumanPose message
        pose_msg = self.create_human_pose_msg(self.trans.squeeze(), smpl_joints)

        # publish HumanPose message
        self.publisher.publish(pose_msg)

    def get_joints_with_ik(self, msg: StampedSkeleton):
        """
        This function converts the xsens markers to the smpl format and then performs inverse kinematic to compute the joints angles
        """

        # save xsens markers with smpl order
        smpl_markers = np.zeros([Xsens.Joints.NUM_KEYPOINTS, 3])
        # NOTE: skip the first marker because xsens has an extra spine marker compared to smpl
        for marker_num in range(1, len(msg.markers)):
            # get the smpl number of the current marker
            smpl_num = Xsens.Joints.get_smpl_num_from_xsens_num(marker_num - 1)
            # get marker coordinates
            marker: Marker = msg.markers[marker_num]
            pos: Point = marker.center.pose.position
            # save coordinates in the array
            smpl_markers[smpl_num] = [pos.x, pos.y, pos.z]

        # get the transformation that aligns the first three markers to the smpl offsets
        H = self.compute_align_transformation(
            smpl_markers[:3], Xsens.Joints.OFFSETS[:3]
        )

        # apply the transformation to the markers
        smpl_markers = TfUtils.apply_transformation(H, smpl_markers)

        # compute IK
        smpl_joints = self.ik.compute_ik(
            smpl_markers,
            range(SmplConstants.NUM_KEYPOINTS),
        )

        # ignore wrists joints (bad result)
        smpl_joints[(20, 21), :] = [0, 0, 0]

        return smpl_joints

    # NOTE: AI generated function, might be wrong
    @staticmethod
    def compute_align_transformation(
        initial_points: np.ndarray,
        target_points: np.ndarray,
    ) -> np.ndarray:
        """
        Compute the best transformation that moves three points [a,b,c] to another three points [x,y,z].

        ---
        ### Args:
        - initial_points (np.ndarray): Array of the three initial points [a, b, c]
        - target_points (np.ndarray): Array of the three target points [x, y, z]

        ---
        ### Returns:
        H (np.ndarray): 4x4 homogeneous matrix that represent the transformation
        """

        # Compute centroids of initial_points and target_points
        initial_centroid = np.mean(initial_points, axis=0)
        target_centroid = np.mean(target_points, axis=0)

        # Center the points (remove the translation component)
        initial_points_centered = initial_points - initial_centroid
        target_points_centered = target_points - target_centroid

        # Compute the optimal rotation matrix using Singular Value Decomposition (SVD)
        M = initial_points_centered.T @ target_points_centered
        U, S, Vt = np.linalg.svd(M)
        R = Vt.T @ U.T

        # Special reflection case: handle improper rotations (det(R) == -1)
        if np.linalg.det(R) < 0:
            Vt[2, :] *= -1
            R = Vt.T @ U.T

        # Compute the translation
        t = target_centroid - R @ initial_centroid

        # Build the 4x4 homogeneous transformation matrix
        H = np.eye(4)
        H[:3, :3] = R
        H[:3, 3] = t

        return H

    @staticmethod
    def tf2H(tf: TransformStamped) -> np.ndarray:
        """
        This function transforms a ROS2 TransformStamped object to a 4x4 numpy matrix

        ---
        ### Args:
        - tf (TransformStamped): input tf object

        ---
        ### Returns:
        - H (np.ndarray): 4x4 homogeneous matrix
        """

        # get translation and rotation as Vector3 and Quaternion
        trans_vec: Vector3 = tf.transform.translation
        rot_quat: Quaternion = tf.transform.rotation

        # convert translation and rotation to lists
        translation = [trans_vec.x, trans_vec.y, trans_vec.z]
        rot_quat = [rot_quat.x, rot_quat.y, rot_quat.z, rot_quat.w]

        # convert quaternion to rotation matrix
        rot_mat = RotConverter.aa2rotmat(RotConverter.quat2aa(rot_quat))

        # create 4x4 H matrix
        H = np.eye(4)
        H[:3, :3] = rot_mat
        H[:3, 3] = translation

        return H

    def create_human_pose_msg(self, trans: np.ndarray, rots: np.ndarray) -> HumanPose:
        """
        This functions creates a HumanPose object with the provided trans and rots

        ---
        ### Args:
        - trans (np.ndarray): array with the body translation (x, y, z)
        - rots (np.ndarray): array with the rotation of each joint, with shape (num_joints, 3)

        ---
        ### Returns:
        - pose_msg (HumanPose): the HumanPose object
        """

        pose_msg = HumanPose()
        pose_msg.header.stamp = (
            self.get_clock().now().to_msg()
        )  # NOTE: which time to use?
        pose_msg.body_model_type = "smpl"
        pose_msg.trans.x, pose_msg.trans.y, pose_msg.trans.z = trans
        pose_msg.num_joints = rots.shape[0]
        pose_msg.rots = rots.flatten().tolist()
        return pose_msg

    def get_marker_trans(self, marker: Marker) -> np.ndarray:
        """
        This function returns the position of the passed marker in the world reference frame (if a tf is available)

        ---
        ### Args:
        - marker (Marker): the marker which holds the position in the xsens reference frame

        ---
        ### Returns:
        - np.ndarray: the position in the world frame with shape (1, 3)
        """

        # get position of the marker in the xsens reference frame
        xsens_pos: Point = marker.center.pose.position
        xsens_pos = [xsens_pos.x, xsens_pos.y, xsens_pos.z]

        # get tf from source to target
        H = self.get_H_matrix()

        # return position of the marker in the world reference frame
        return TfUtils.apply_transformation(H, xsens_pos)

    def get_link_rot(
        self,
        link: Link,
        euler_correction: Union[list, np.ndarray] = [0, 0, 0],
    ) -> np.ndarray:
        """
        This function returns the orientation of a Link in axis-angle format.
        The orientation will be altered by the euler_correction parameter if given.

        ---
        ### Args:
        - link (Link): the link which holds the orientation
        - euler_correction (list, np.ndarray): the correction in degrees to apply,
            the euler sequence is ZXY and the default value is [0, 0, 0] (no correction)

        ---
        ### Returns:
        - np.ndarray: the orientation of the link in the axis-angle format
        """

        # get orientation of the link to get the orientation of the skeleton
        link_quat: Quaternion = link.center.pose.orientation
        link_quat = [link_quat.x, link_quat.y, link_quat.z, link_quat.w]

        # check for NaN values
        if any(np.isnan(link_quat)):
            self.get_logger().debug(
                f"Link quaternion contains NaN values: {link_quat}, returning zeros as orientation"
            )
            return np.zeros(3)

        # add the correction matrix
        link_rot_mat = RotConverter.aa2rotmat(RotConverter.quat2aa(link_quat))
        correction_rot_mat = RotConverter.euler2rotmat(
            euler_correction, eul_degrees=True
        )
        link_rot_mat = link_rot_mat @ correction_rot_mat

        # get tf from source to target
        H = self.get_H_matrix()

        # change reference from xsens to world
        link_rot_mat = H[:3, :3] @ link_rot_mat

        # return orientation in axis-angle
        return RotConverter.rotmat2aa(link_rot_mat)

    def get_H_matrix(self) -> np.ndarray:
        """
        This function returns the homogeneous matrix that represent the transformation
        from the source_frame to the target_frame. Returns identity if the tf cannot be found.

        ---
        ### Returns:
        - H (np.ndarray): 4x4 homgeneous matrix
        """

        try:
            tf: TransformStamped = self.tf_buffer.lookup_transform(
                self.tf_target_frame,
                self.tf_source_frame,
                Time(),
            )
            H = self.tf2H(tf)
        except TransformException as ex:
            self.get_logger().debug(
                f"Could not transform {self.tf_target_frame} to {self.tf_source_frame}: {ex}"
            )
            H = np.eye(4)
        return H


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
