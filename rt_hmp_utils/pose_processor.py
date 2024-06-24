# This Python file uses the following encoding: utf-8

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor as PD

import os, sys
import numpy as np
from rt_hmp_interfaces.msg import Pose

from .model_processors import *

# enable colorized output for ROS2
os.environ["RCUTILS_COLORIZED_OUTPUT"] = "1"


class PoseProcessor(Node):
    """
    ROS2 node to process Pose messages.
    """

    def __init__(self):
        super().__init__("pose_processor")
        self.get_logger().info(f"Node pose_processor started")

        # declare parameters
        self.declare_parameters(
            namespace="",
            parameters=[
                (
                    "past_frames",
                    50,
                    PD(description="number of frames to process in the hmp model"),
                ),
                (
                    "prediction_frames",
                    25,
                    PD(description="number of frames to predict in the hmp model"),
                ),
                (
                    "hmp_model",
                    "PVRED",
                    PD(
                        description="hmp model to use: 'PVRED', 'HRI', 'STT', 'DMGNN' or 'ZERO'"
                    ),
                ),
                (
                    "config_file_path",
                    "",
                    PD(description="path to the config file"),
                ),
                (
                    "checkpoint_file_path",
                    "",
                    PD(description="path to the checkpoint file"),
                ),
            ],
        )

        # create subscription
        self.subscription = self.create_subscription(
            msg_type=Pose,
            topic="pose_topic",
            callback=self.pose_processor_callback,
            qos_profile=10,
        )
        self.subscription  # prevent unused variable warning

        # other initializations
        self.past_frames = self.get_parameter("past_frames").value
        self.prediction_frames = self.get_parameter("prediction_frames").value
        self.hmp_model = self.get_parameter("hmp_model").value
        self.config_file_path = os.path.expanduser(
            self.get_parameter("config_file_path").value
        )
        self.checkpoint_file_path = os.path.expanduser(
            self.get_parameter("checkpoint_file_path").value
        )
        self.processor = self.get_processor(self.hmp_model)
        self.rots = None
        self.trans = None
        self.total_frames = 0

        # log initialization complete
        self.get_logger().info(f"Initialization complete.")

    def pose_processor_callback(self, msg: Pose):
        """
        Callback function to process Pose messages.
        """

        # increment total frames
        self.total_frames += 1

        # set body model type
        self.body_model_type = msg.body_model_type

        # create buffers if not initialized
        if self.rots is None or self.trans is None:
            self.rots = np.zeros((self.past_frames, msg.num_joints, 3))
            self.trans = np.zeros((self.past_frames, 1, 3))

        # shift the buffers back by one
        self.rots = np.roll(self.rots, -1, axis=0)
        self.trans = np.roll(self.trans, -1, axis=0)

        # update last buffer element
        self.rots[-1, :, :] = np.array(msg.rots.tolist()).reshape(msg.num_joints, 3)
        self.trans[-1, :, :] = np.array([msg.trans.x, msg.trans.y, msg.trans.z])

        # check if the buffers are full
        if self.total_frames < self.past_frames:
            return

        # process the buffers with the hmp model
        predicted_rots, predicted_trans = self.processor.process(self.rots, self.trans)

        self.get_logger().info(f"Predicted rots shape: {predicted_rots.shape}")
        # TODO: publish the prediction

    def get_processor(self, hmp_model: str) -> BaseProcessor:
        """
        Return the correct HMP model processor.

        ---
        ### Args:
        - `hmp_model` (str): HMP model to use, one of 'PVRED', 'HRI', 'STT', 'DMGNN' or 'ZERO'.

        ---
        ### Returns:
        - `processor` (BaseProcessor): Processor for the given HMP model.
        """

        if hmp_model == "DMGNN":
            self.get_logger().info(f"Loading DMGNN model")
            return DmgnnProcessor()
        elif hmp_model == "HRI":
            self.get_logger().info(f"Loading HRI model")
            return HriProcessor()
        elif hmp_model == "PVRED":
            self.get_logger().info(f"Loading PVRED model")
            return PvredProcessor(
                self.past_frames,
                self.prediction_frames,
                self.config_file_path,
                self.checkpoint_file_path,
            )
        elif hmp_model == "STT":
            self.get_logger().info(f"Loading STT model")
            return SttProcessor()
        elif hmp_model == "ZERO":
            self.get_logger().info(f"Loading Zero-Velocity model")
            return ZeroVelocityProcessor(self.prediction_frames)
        else:
            self.get_logger().error(f"Invalid HMP model: {hmp_model}")
            sys.exit()


def main():
    """
    Main function to start the pose_processor node.
    """

    rclpy.init()
    node = PoseProcessor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print(f"\rNode pose_processor stopped", flush=True)
