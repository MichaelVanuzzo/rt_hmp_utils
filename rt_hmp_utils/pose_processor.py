# This Python file uses the following encoding: utf-8

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor as PD
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

import os, sys, time
import numpy as np
from enum import Enum
from rt_hmp_interfaces.msg import Pose

from .model_processors import *

# enable colorized output for ROS2
os.environ["RCUTILS_COLORIZED_OUTPUT"] = "1"


class PoseProcessor(Node):
    """
    ROS2 node to process Pose messages.
    """
    class HmpModels(Enum):
        DMGNN = "DMGNN"
        HRI = "HRI"
        PVRED = "PVRED"
        ZERO = "ZERO"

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
                        description=f"hmp model to use among {[model.name for model in self.HmpModels]}",
                    ),
                ),
                (
                    "config_file_dmgnn",
                    "",
                    PD(description="path to the config file of dmgnn"),
                ),
                (
                    "checkpoint_dmgnn",
                    "",
                    PD(description="path to the checkpoint file of dmgnn"),
                ),
                (
                    "config_file_hri",
                    "",
                    PD(description="path to the config file of hri"),
                ),
                (
                    "checkpoint_hri",
                    "",
                    PD(description="path to the checkpoint file of hri"),
                ),
                (
                    "config_file_pvred",
                    "",
                    PD(description="path to the config file of pvred"),
                ),
                (
                    "checkpoint_pvred",
                    "",
                    PD(description="path to the checkpoint file of pvred"),
                ),
                (
                    "save_prediction",
                    -1,
                    PD(
                        description="if set, a prediction will be saved from (save_prediction-past_frames) to (save_prediction+prediction_frames) in a .npy file"
                    ),
                ),
                (
                    "save_prediction_path",
                    "",
                    PD(
                        description="directory where the prediction will be saved if save_prediction is set"
                    ),
                ),
            ],
        )

        # create quality of service profile
        qos_profile = QoSProfile(
            history=QoSHistoryPolicy.KEEP_ALL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )

        # create subscription
        self.subscription = self.create_subscription(
            msg_type=Pose,
            topic="pose_topic",
            callback=self.pose_processor_callback,
            qos_profile=qos_profile,
        )
        self.subscription  # prevent unused variable warning

        # initialize config files and checkpoints
        self.config_file = {}
        self.checkpoint = {}
        for model in self.HmpModels:
            if model == self.HmpModels.ZERO:
                self.config_file[model] = ""
                self.checkpoint[model] = ""
            else:
                self.config_file[model] = os.path.expanduser(
                    self.get_parameter(f"config_file_{model.name.lower()}").value
                )
                self.checkpoint[model] = os.path.expanduser(
                    self.get_parameter(f"checkpoint_{model.name.lower()}").value
                )

        # other initializations
        self.past_frames = self.get_parameter("past_frames").value
        self.prediction_frames = self.get_parameter("prediction_frames").value
        self.hmp_model = self.HmpModels[self.get_parameter("hmp_model").value]
        self.processor = self.get_processor(self.hmp_model)
        self.rots = None
        self.trans = None
        self.total_frames = 0
        self.save_prediction = self.get_parameter("save_prediction").value
        self.save_prediction_path = os.path.expanduser(
            self.get_parameter("save_prediction_path").value
        )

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

        # TODO: create buffers as torch tensors instead of numpy arrays to improve efficiency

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
        start_time = time.time()
        try:
            predicted_rots, predicted_trans = self.processor.process(
                self.body_model_type, self.rots, self.trans
            )
        except Exception as e:
            self.get_logger().error(f"{e}")
            return
        end_time = time.time()
        process_time = (end_time - start_time) * 1000
        process_fps = 1000 / process_time

        self.get_logger().info(
            f"[{process_time:.0f}ms|{process_fps:.1f}fps] Predicted rots: {predicted_rots.shape}"
        )

        # TODO: publish the prediction

        # save prediction according to the save_prediction parameter
        if (
            self.save_prediction > self.past_frames
            and self.total_frames == self.save_prediction
        ):
            self.save_prediction_npy(predicted_rots)

    def get_processor(self, hmp_model: HmpModels) -> BaseProcessor:
        """
        Return the correct HMP model processor. Throws an error if the model is not recognized
        or the config/checkpoint files are not found.

        ---
        ### Args:
        - `hmp_model` (HmpModels): HMP model to use, available options are defined in the HmpModels enum.

        ---
        ### Returns:
        - `processor` (BaseProcessor): Processor for the given HMP model.
        """

        # check if the model is recognized
        if hmp_model not in self.HmpModels:
            self.get_logger().error(f"Invalid HMP model: {hmp_model.name}")
            sys.exit()

        # get config_file and checkpoint
        config_file = self.config_file[hmp_model]
        checkpoint = self.checkpoint[hmp_model]

        # check if the config_file and checkpoint exist
        if not os.path.exists(config_file) and hmp_model != self.HmpModels.ZERO:
            self.get_logger().error(
                f"{hmp_model.name} config file not found: {config_file}"
            )
            sys.exit()
        if not os.path.exists(checkpoint) and hmp_model != self.HmpModels.ZERO:
            self.get_logger().error(
                f"{hmp_model.name} checkpoint file not found: {checkpoint}"
            )
            sys.exit()

        # load the correct processor
        self.get_logger().info(f"Loading {hmp_model.name} model")
        try:
            if hmp_model == self.HmpModels.DMGNN:
                return DmgnnProcessor(
                    self.past_frames,
                    self.prediction_frames,
                    config_file,
                    checkpoint,
                )
            elif hmp_model == self.HmpModels.HRI:
                return HriProcessor(
                    self.past_frames,
                    self.prediction_frames,
                    config_file,
                    checkpoint,
                )
            elif hmp_model == self.HmpModels.PVRED:
                return PvredProcessor(
                    self.past_frames,
                    self.prediction_frames,
                    config_file,
                    checkpoint,
                )
            elif hmp_model == self.HmpModels.ZERO:
                return ZeroVelocityProcessor(
                    self.past_frames,
                    self.prediction_frames,
                    config_file,
                    checkpoint,
                )
            else:
                self.get_logger().error(
                    f"How did you get here? :-) Here's your error: Invalid HMP model: {hmp_model.name}"
                )
                sys.exit()
        except Exception as e:
            self.get_logger().error(f"{e}")
            sys.exit()

    def save_prediction_npy(self, predicted_rots: np.ndarray) -> None:
        """
        Concatenate the rots and the predicted rots and save to a .npy file.

        ---
        ### Args:
        - `predicted_rots` (np.ndarray): Predicted rotations.
        """

        # concatenate the rots and predicted_rots
        saved_sequence = np.concatenate((self.rots, predicted_rots), axis=0)

        # create the save directory if it does not exist
        os.makedirs(self.save_prediction_path, exist_ok=True)

        # set the save path
        filename = f"{self.hmp_model.name}_{self.body_model_type}.npy"
        save_path = os.path.join(self.save_prediction_path, filename)

        # save the sequence
        np.save(save_path, saved_sequence)
        self.get_logger().warning(
            f"""Saved sequence [{self.total_frames-self.past_frames}:{self.total_frames}->{self.total_frames+self.prediction_frames}] to {save_path}"""
        )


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
