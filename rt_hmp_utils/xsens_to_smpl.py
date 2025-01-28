# This Python file uses the following encoding: utf-8

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor as PD
from rclpy.parameter import Parameter

from tf2_ros import TransformBroadcaster
from tf_transformations import quaternion_from_euler, quaternion_multiply, quaternion_matrix

from std_msgs.msg import Header
from geometry_msgs.msg import Vector3, Point, Quaternion, Pose, TransformStamped
from rt_hmp_interfaces.msg import HumanPose
from hiros_skeleton_msgs.msg import StampedSkeleton, Marker as StampedSkeletonMarker, Link as StampedSkeletonLink

import yaml
import math
import numpy as np
from typing import Union, List

from hmp_utils import SmplConstants, InverseKinematics, ForwardKinematics, RotConverter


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
                    "input_mvn_skeleton_topic",
                    "",
                    PD(
                        description="mvn skeleton topic",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (
                    "output_human_pose_topic",
                    "",
                    PD(
                        description="output topic for HumanPose messages",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (
                    "output_smpl_skeleton_topic",
                    "",
                    PD(
                        description="output topic for StampedSkeleton messages in smpl format",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (
                    "skeleton_id",
                    -1,
                    PD(
                        description="skeleton id",
                        type=Parameter.Type.INTEGER.value,
                    ),
                ),
                (
                    "publish_smpl_skeleton_tfs",
                    False,
                    PD(
                        description="publish tf messages for the smpl skeleton",
                        type=Parameter.Type.BOOL.value,
                    ),
                ),
                (
                    "mvn2smpl_mapping_file_path",
                    "",
                    PD(
                        description="path to the file with the mapping from mvn to smpl joints",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
            ],
        )

        # load the mapping from mvn to smpl joints
        if self.get_parameter("mvn2smpl_mapping_file_path").value:
            with open(self.get_parameter("mvn2smpl_mapping_file_path").value, "r") as file:
                self.mvn2smpl_mapping = yaml.safe_load(file)["mvn2smpl_mapping"]
            self.get_logger().info(f"Loaded mvn2smpl_mapping: {self.mvn2smpl_mapping}")
        else:
            rclpy.shutdown()
            raise RuntimeError("Parameter mvn2smpl_mapping_file_path not set")

        # create subscription to mvn skeleton topic
        self.skeleton_sub = self.create_subscription(
            msg_type=StampedSkeleton,
            topic=self.get_parameter("input_mvn_skeleton_topic").value,
            callback=self.skeleton_callback,
            qos_profile=10,
        )

        # create publisher for HumanPose messages
        self.human_pose_publisher = self.create_publisher(
            msg_type=HumanPose,
            topic=self.get_parameter("output_human_pose_topic").value,
            qos_profile=10,
        )

        # create publisher for HumanPose messages
        if self.get_parameter("output_smpl_skeleton_topic").value:
            self.smpl_skeleton_publisher = self.create_publisher(
                msg_type=StampedSkeleton,
                topic=self.get_parameter("output_smpl_skeleton_topic").value,
                qos_profile=10,
            )
            self.skeleton_id = self.get_parameter("skeleton_id").value
            self.publish_smpl_skeleton = True
        else:
            self.publish_smpl_skeleton = False

        # create publisher for tf messages
        if self.get_parameter("publish_smpl_skeleton_tfs").value:
            self.tf_broadcaster = TransformBroadcaster(self)
            self.publish_smpl_skeleton_tfs = True
        else:
            self.publish_smpl_skeleton_tfs = False

        # initialize inverse kinematics
        self.ik = InverseKinematics(SmplConstants.OFFSETS, SmplConstants.PARENTS)
        self.ik.set_body_model_type(SmplConstants.BODY_MODEL_TYPE)

        # initialize forward kinematics
        self.fk = ForwardKinematics(parents=SmplConstants.PARENTS, offsets=SmplConstants.OFFSETS)
        self.fk.set_body_model_type(SmplConstants.BODY_MODEL_TYPE)

        # log initialization complete
        self.get_logger().info(f"Initialization complete.")

    def skeleton_callback(self, msg: StampedSkeleton):
        """
        Callback function to process skeleton message from XSens MVN suit and publish HumanPose message.
        """

        # get translation from the first marker
        translation = XSensToSmpl.point2np(msg.markers[0].center.pose.position)
        # subtract the smpl pelvis offset to make the pelvis coincide with the StampedSkeleton's
        translation -= np.array(SmplConstants.OFFSETS[0])

        # initialize array to store the markers in smpl format
        mvn2smpl_markers = np.zeros([SmplConstants.NUM_KEYPOINTS, 3])

        # iterate over the markers in the mvn skeleton and map them to the smpl skeleton
        for mvn_marker in msg.markers:
            # skip markers that are not in the mapping
            if mvn_marker.name not in self.mvn2smpl_mapping:
                continue

            smpl_marker_name = self.mvn2smpl_mapping[mvn_marker.name]
            smpl_marker_idx = SmplConstants.JOINT_NAMES.index(smpl_marker_name)
            position: Point = mvn_marker.center.pose.position
            mvn2smpl_markers[smpl_marker_idx] = [position.x, position.y, position.z]

            # add left and right hand markers to the smpl markers based on the wrist markers orientation and position in the mvn skeleton
            if mvn_marker.name == "jLeftWrist":
                left_hand_position = XSensToSmpl.calculate_new_position(pose=mvn_marker.center.pose, movement_direction=Vector3(x=0, y=1, z=0), distance=0.1)
                mvn2smpl_markers[SmplConstants.JOINT_NAMES.index("left_hand")] = [left_hand_position.x, left_hand_position.y, left_hand_position.z]

            if mvn_marker.name == "jRightWrist":
                right_hand_position = XSensToSmpl.calculate_new_position(pose=mvn_marker.center.pose, movement_direction=Vector3(x=0, y=-1, z=0), distance=0.1)
                mvn2smpl_markers[SmplConstants.JOINT_NAMES.index("right_hand")] = [right_hand_position.x, right_hand_position.y, right_hand_position.z]

        smpl_joints = self.ik.compute_ik(mvn2smpl_markers, range(SmplConstants.NUM_KEYPOINTS), ignore_root_joint=False)

        # publish the HumanPose message
        pose_msg = HumanPose()
        pose_msg.header = msg.header
        pose_msg.body_model_type = "smpl"
        pose_msg.trans.x, pose_msg.trans.y, pose_msg.trans.z = translation.squeeze()
        pose_msg.num_joints = smpl_joints.shape[0]
        pose_msg.rots = smpl_joints.flatten().tolist()
        self.human_pose_publisher.publish(pose_msg)

        # publish the smpl skeleton
        if self.publish_smpl_skeleton:
            smpl_markers = self.fk.compute_fk(smpl_joints, root_translation=translation, apply_root_rotation=True)
            smpl_skeleton_msg = StampedSkeleton()
            smpl_skeleton_msg.header = msg.header
            smpl_skeleton_msg.id = self.skeleton_id

            smpl_skeleton_msg = self.add_skeleton_markers(smpl_skeleton_msg, smpl_markers, smpl_joints, SmplConstants.JOINT_NAMES, is_smpl=True)
            smpl_skeleton_msg = self.add_skeleton_links(smpl_skeleton_msg, SmplConstants.PARENTS)

            smpl_skeleton_msg.bounding_box.center.pose.position = XSensToSmpl.compute_points_centroid(
                [marker.center.pose.position for marker in smpl_skeleton_msg.markers]
            )

            self.smpl_skeleton_publisher.publish(smpl_skeleton_msg)

            # publish the tf messages
            if self.publish_smpl_skeleton_tfs:
                # Publish marker transforms
                for marker in smpl_skeleton_msg.markers:
                    if marker.center.pose is not None:
                        tf_name = f"s{self.skeleton_id}_m{marker.id}"
                        self.tf_broadcaster.sendTransform(XSensToSmpl.pose2tf(header=msg.header, frame_id_name=tf_name, pose=marker.center.pose))

                # Publish link transforms
                for link in smpl_skeleton_msg.links:
                    if link.center.pose is not None:
                        tf_name = f"s{self.skeleton_id}_l{link.id}"
                        self.tf_broadcaster.sendTransform(XSensToSmpl.pose2tf(header=msg.header, frame_id_name=tf_name, pose=link.center.pose))

    @staticmethod
    def add_skeleton_markers(
        skeleton: StampedSkeleton,
        markres: Union[list, np.ndarray],
        angles: Union[list, np.ndarray],
        marker_names: list = None,
        is_smpl: bool = True,
    ) -> StampedSkeleton:
        """
        Add markers to the skeleton based on the provided marker positions and orientations.

        Args:
        - skeleton (StampedSkeleton): the skeleton object
        - markres (Union[list, np.ndarray]): list or array with the marker positions
        - angles (Union[list, np.ndarray]): list or array with the marker orientations in axis-angle format
        - marker_names (list): list with the names of the markers
        - is_smpl (bool): whether the markers are in SMPL format

        Returns:
        - skeleton (StampedSkeleton): the skeleton object with the markers added
        """

        marker_names = marker_names or []

        # Create a StampedSkeletonMarker object for each marker and add it to the skeleton
        for marker_idx in range(len(markres)):
            stamped_skeleton_marker = StampedSkeletonMarker()
            stamped_skeleton_marker.id = marker_idx
            stamped_skeleton_marker.name = marker_names[marker_idx] if marker_idx < len(marker_names) else f"joint_{marker_idx}"
            stamped_skeleton_marker.center.pose.position = Point(x=markres[marker_idx][0], y=markres[marker_idx][1], z=markres[marker_idx][2])
            orientation = RotConverter.aa2quat(angles[marker_idx])
            if is_smpl and marker_idx == 0:
                # Correct the orientation of the pelvis marker (SMPL uses a different orientation convention)
                orientation_offset = quaternion_from_euler(0, -math.pi / 2, -math.pi / 2)
                corrected_orientation = quaternion_multiply(orientation, orientation_offset)
                stamped_skeleton_marker.center.pose.orientation = Quaternion(
                    x=corrected_orientation[0], y=corrected_orientation[1], z=corrected_orientation[2], w=corrected_orientation[3]
                )
            else:
                stamped_skeleton_marker.center.pose.orientation = Quaternion(x=orientation[0], y=orientation[1], z=orientation[2], w=orientation[3])

            skeleton.markers.append(stamped_skeleton_marker)

        skeleton.max_markers = len(skeleton.markers)
        return skeleton

    @staticmethod
    def add_skeleton_links(skeleton: StampedSkeleton, marker_parents: list) -> StampedSkeleton:
        """
        Add links to the skeleton based on the parent marker of each marker.

        Args:
        - skeleton (StampedSkeleton): the skeleton object
        - marker_parents (list): list with the parent marker index of each marker

        Returns:
        - skeleton (StampedSkeleton): the skeleton object with the links added
        """

        # Create a StampedSkeletonLink object for each link and add it to the skeleton
        for child_idx, parent_idx in enumerate(marker_parents):
            if parent_idx == -1:
                continue
            parent_marker: StampedSkeletonMarker = next((marker for marker in skeleton.markers if marker.id == parent_idx), None)
            if parent_marker is None:
                continue
            child_marker: StampedSkeletonMarker = next((marker for marker in skeleton.markers if marker.id == child_idx), None)
            if child_marker is None:
                continue

            link = StampedSkeletonLink()
            link.id = parent_idx * 1000 + child_idx
            link.name = f"{parent_marker.name}_{child_marker.name}"
            link.parent_marker = parent_idx
            link.child_marker = child_idx
            link.center.pose.position = XSensToSmpl.lerp_points(parent_marker.center.pose.position, child_marker.center.pose.position, 0.5)
            link.center.pose.orientation = parent_marker.center.pose.orientation

            skeleton.links.append(link)

        skeleton.max_links = len(skeleton.links)
        return skeleton

    @staticmethod
    def point2np(p: Point) -> np.ndarray:
        """Convert ROS 2 Point to numpy array."""
        return np.array([p.x, p.y, p.z])

    @staticmethod
    def np2point(arr: np.ndarray) -> Point:
        """Convert numpy array to ROS 2 Point."""
        return Point(x=float(arr[0]), y=float(arr[1]), z=float(arr[2]))

    @staticmethod
    def lerp_points(p1: Point, p2: Point, t: float) -> Point:
        """
        Linearly interpolate between two ROS 2 Points using numpy.

        Args:
            p1: Starting point
            p2: End point
            t: Interpolation parameter (0.0 to 1.0)

        Returns:
            Interpolated Point
        """
        np_p1 = XSensToSmpl.point2np(p1)
        np_p2 = XSensToSmpl.point2np(p2)

        return XSensToSmpl.np2point(np_p1 + t * (np_p2 - np_p1))

    @staticmethod
    def compute_points_centroid(points: List[Point]) -> Point:
        """
        Compute centroid of a list of Points.

        Args:
            points: List of Points
        Returns:
            Point: The centroid
        """
        # Convert points to numpy array
        points_array = np.stack([XSensToSmpl.point2np(p) for p in points])

        # Compute mean
        centroid = np.mean(points_array, axis=0)

        return XSensToSmpl.np2point(centroid)

    @staticmethod
    def pose2tf(header: Header, frame_id_name: str, pose: Pose) -> TransformStamped:
        """
        Convert a Pose message to a TransformStamped message.

        Args:
            header: The header of the message
            frame_id_name: The name of the frame
            pose: The pose message

        Returns:
            TransformStamped: The transform message
        """
        transform_msg = TransformStamped()

        # Set header
        transform_msg.header = header

        # Set frame ID
        transform_msg.child_frame_id = frame_id_name

        # Set transform
        transform_msg.transform.translation.x = pose.position.x
        transform_msg.transform.translation.y = pose.position.y
        transform_msg.transform.translation.z = pose.position.z

        transform_msg.transform.rotation.x = pose.orientation.x
        transform_msg.transform.rotation.y = pose.orientation.y
        transform_msg.transform.rotation.z = pose.orientation.z
        transform_msg.transform.rotation.w = pose.orientation.w

        return transform_msg

    @staticmethod
    def calculate_new_position(pose: Pose, movement_direction: Vector3, distance=1.0) -> Point:
        """
        Calculate the new position of a point after moving it in a direction.

        Args:
            pose: The initial pose
            movement_direction: The direction of movement
            distance: The distance to move

        Returns:
            Point: The new position
        """

        # Convert quaternion to rotation matrix
        rotation_matrix = quaternion_matrix([pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])

        # Calculate the adjusted direction using dot product directly
        adjusted_direction = rotation_matrix[:3, :3].dot([movement_direction.x, movement_direction.y, movement_direction.z])

        # Compute and return the new position directly
        return Point(
            x=pose.position.x + adjusted_direction[0] * distance,
            y=pose.position.y + adjusted_direction[1] * distance,
            z=pose.position.z + adjusted_direction[2] * distance,
        )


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

    node.destroy_node()
    rclpy.shutdown()
