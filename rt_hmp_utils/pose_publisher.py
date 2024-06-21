# This Python file uses the following encoding: utf-8

import os, sys
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor as PD

from rt_hmp_interfaces.msg import Pose
from hmp_utils import MocapLoader, MocapData, H36MConstants


class PosePublisher(Node):
    """
    ROS2 node to publish Pose messages from `h3.6m` and `amass` datasets.
    """

    def __init__(self):
        super().__init__("pose_publisher")
        self.get_logger().info(f"Node pose_publisher started")

        # declare parameters
        self.declare_parameters(
            namespace="",
            parameters=[
                ("framerate", 25, PD(description="fps")),
                (
                    "dataset",
                    "h36m",
                    PD(description="dataset to use: 'amass' or 'h36m'"),
                ),
                (
                    "dataset_path",
                    "~/datasets/",
                    PD(description="absolute path of the dataset folder"),
                ),
            ],
        )

        # create publisher
        self.publisher = self.create_publisher(
            msg_type=Pose, topic="pose_topic", qos_profile=10
        )

        # create timer
        self.framerate = self.get_parameter("framerate").value
        self.frame_interval = 1.0 / self.framerate
        self.timer = self.create_timer(self.frame_interval, self.timer_callback)

        # load dataset
        self.dataset = self.get_parameter("dataset").value
        self.dataset_path = self.get_parameter("dataset_path").value
        if self.dataset == "amass":
            # TODO: load amass dataset
            self.body_model_type = "smpl"
        elif self.dataset == "h36m":
            self.dataset_path = os.path.expanduser(
                os.path.join(self.dataset_path, "h3.6m/dataset")
            )
            self.load_h36m(self.dataset_path)
            self.body_model_type = "h36m"

        # other initializations
        self.sequence = 0
        self.frame = 0
        self.total_frames = 0

    def timer_callback(self):
        """
        Timer callback function to publish Pose messages.
        """

        # get mocap data
        mocap: MocapData = self.dataset[self.sequence]

        # create Pose message
        msg = Pose()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.body_model_type = self.body_model_type
        msg.trans.x, msg.trans.y, msg.trans.z = mocap.trans[self.frame, 0, :]
        rots = mocap.rots[self.frame, :, :]
        msg.num_joints = rots.shape[0]
        msg.rots = rots.flatten().tolist()

        # publish Pose message
        self.publisher.publish(msg)

        # update frame counter
        self.frame += 1

        # print every second
        if self.frame % self.framerate == 0:
            self.get_logger().info(f"Sequence {self.sequence}: {self.frame} frames")

        # update sequence counter
        if self.frame >= mocap.trans.shape[0]:
            self.sequence += 1
            self.total_frames += self.frame
            self.frame = 0

        # terminate callback if all sequences have been published
        if self.sequence >= len(self.dataset):
            self.get_logger().info(
                f"Finished publishing {self.sequence} sequences: {self.total_frames} total frames"
            )
            sys.exit()

    def load_h36m(self, path: str):
        """
        Load Human3.6M dataset from the given path.
        """

        self.get_logger().info(f"Loading H36M dataset")
        mocap_loader = MocapLoader(
            body_model_type=H36MConstants.BODY_MODEL_TYPE,
            keypoint_ids_to_load=H36MConstants.KEYPOINTS,
        )
        actions = [
            "walking",
            "eating",
            "smoking",
            "discussion",
            "directions",
            "greeting",
            "phoning",
            "posing",
            "purchases",
            "sitting",
            "sittingdown",
            "takingphoto",
            "waiting",
            "walkingdog",
            "walkingtogether",
        ]
        subjects = [1, 5, 6, 7, 8, 9, 11]
        subactions = [1, 2]
        self.dataset = []
        for subj in subjects:
            for action in actions:
                for subact in subactions:
                    filename = f"{path}/S{subj}/{action}_{subact}.txt"
                    self.dataset.append(mocap_loader.load_mocap(filename))
        self.get_logger().info(f"Loaded {len(self.dataset)} sequences")


def main():
    """
    Main function to start the pose_publisher node.
    """

    rclpy.init()
    node = PosePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print(f"\rNode pose_publisher stopped", flush=True)
