# This Python file uses the following encoding: utf-8

import os, sys
import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor as PD
from rclpy.parameter import Parameter

from rt_hmp_interfaces.msg import HumanPose
from hmp_utils import MocapLoader, MocapData, H36MConstants, SmplConstants

# enable colorized output for ROS2
os.environ["RCUTILS_COLORIZED_OUTPUT"] = "1"


class PosePublisher(Node):
    """
    ROS2 node to publish HumanPose messages from `h3.6m` and `amass` datasets.
    """

    def __init__(self):
        super().__init__("pose_publisher")
        self.get_logger().info(f"Node pose_publisher started")

        # declare parameters
        self.declare_parameters(
            namespace="",
            parameters=[
                (
                    "output_topic",
                    "pose",
                    PD(
                        description="output topic for HumanPose messages",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (
                    "framerate",
                    25,
                    PD(
                        description="fps for pose publishing",
                        type=Parameter.Type.INTEGER.value,
                    ),
                ),
                (
                    "resample",
                    False,
                    PD(
                        description="resample mocap data to match framerate",
                        type=Parameter.Type.BOOL.value,
                    ),
                ),
                (
                    "dataset",
                    "h36m",
                    PD(
                        description="dataset to use: 'amass' or 'h36m'",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (
                    "dataset_path",
                    "~/datasets/",
                    PD(
                        description="absolute path of the dataset folder",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
            ],
        )

        # create publisher
        output_topic = self.get_parameter("output_topic").value
        self.publisher = self.create_publisher(HumanPose, output_topic, 10)

        # create timer
        self.framerate = self.get_parameter("framerate").value
        self.frame_interval = 1.0 / self.framerate
        self.timer = self.create_timer(self.frame_interval, self.timer_callback)

        # load dataset
        self.dataset = self.get_parameter("dataset").value
        self.dataset_path = self.get_parameter("dataset_path").value
        self.resample = self.get_parameter("resample").value
        if self.dataset == "amass":
            self.load_amass(os.path.expanduser(self.dataset_path))
            self.body_model_type = "smpl"
        elif self.dataset == "h36m":
            self.load_h36m(os.path.expanduser(self.dataset_path))
            self.body_model_type = "h36m"
        else:
            self.get_logger().error(f"Invalid dataset: {self.dataset}")
            sys.exit()

        # other initializations
        self.sequence = 0
        self.frame = 0
        self.total_frames = 0

    def timer_callback(self):
        """
        Timer callback function to publish HumanPose messages.
        """

        # get mocap data
        mocap: MocapData = self.dataset[self.sequence]

        # print framerate at sequence start
        if self.frame == 0:
            self.get_logger().info(f"Start of sequence {self.sequence} ({self.framerate} fps)")
            # check mocap framerate
            if self.framerate != mocap.framerate:
                self.get_logger().warning(f"Mocap framerate ({mocap.framerate}) does not match node framerate ({self.framerate})")

        # create HumanPose message
        msg = HumanPose()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.body_model_type = self.body_model_type
        msg.trans.x, msg.trans.y, msg.trans.z = mocap.trans[self.frame, 0, :]
        rots = mocap.rots[self.frame, :, :]
        msg.num_joints = rots.shape[0]
        msg.rots = rots.flatten().tolist()

        # publish HumanPose message
        self.publisher.publish(msg)

        # update frame counter
        self.frame += 1

        # print every second
        if self.frame % self.framerate == 0:
            self.get_logger().info(f"Sequence {self.sequence}: {self.frame} frames")

        # update sequence counter
        if self.frame >= mocap.trans.shape[0]:
            self.get_logger().info(f"End of sequence {self.sequence}: {self.frame} frames")
            self.sequence += 1
            self.total_frames += self.frame
            self.frame = 0

        # terminate node execution if all sequences have been published
        if self.sequence >= len(self.dataset):
            self.get_logger().info(f"Finished publishing {self.sequence} sequences: {self.total_frames} total frames")
            sys.exit()

    def load_h36m(self, path: str):
        """
        Load Human3.6M dataset from the given path.
        """

        self.get_logger().info(f"Loading H36M dataset from {path}")
        target_framerate = self.framerate if self.resample else None
        mocap_loader = MocapLoader(
            body_model_type=H36MConstants.BODY_MODEL_TYPE,
            keypoint_ids_to_load=H36MConstants.KEYPOINTS,
            target_framerate=target_framerate,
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
                    try:
                        mocap = mocap_loader.load_mocap(filename)
                        self.dataset.append(mocap)
                    except Exception as e:
                        self.get_logger().error(f"Error loading {filename}: {e}")
        self.get_logger().info(f"Loaded {len(self.dataset)} sequences")

    def load_amass(self, path: str):
        """
        Load AMASS dataset from the given path.
        """

        self.get_logger().info(f"Loading AMASS dataset from {path}")
        target_framerate = self.framerate if self.resample else None
        mocap_loader = MocapLoader(
            body_model_type=SmplConstants.BODY_MODEL_TYPE,
            keypoint_ids_to_load=SmplConstants.KEYPOINTS,
            target_framerate=target_framerate,
        )
        self.dataset = []
        for root, dirs, files in os.walk(path):
            for file in files:
                if file.endswith(".npz"):
                    file_path = os.path.join(root, file)
                    try:
                        mocap = mocap_loader.load_mocap(file_path)
                        self.dataset.append(mocap)
                    except Exception as e:
                        self.get_logger().error(f"Error loading {file_path}: {e}")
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
