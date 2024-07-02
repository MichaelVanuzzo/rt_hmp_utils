# This Python file uses the following encoding: utf-8

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor as PD
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy

import os, sys, time
import numpy as np
from enum import Enum
from rt_hmp_interfaces.msg import Pose, PoseSeq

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
                    "processor_framerate",
                    10,
                    PD(description="framerate at which the processor runs"),
                ),
                (
                    "hmp_model",
                    "PVRED",
                    PD(
                        description=f"hmp model to use among {[model.name for model in self.HmpModels]}",
                    ),
                ),
                (
                    "config_file",
                    "",
                    PD(description="path to the config file"),
                ),
                (
                    "checkpoint",
                    "",
                    PD(description="path to the checkpoint file"),
                ),
                (
                    "save_prediction",
                    -1,
                    PD(
                        description="if set, a prediction will be saved from (save_prediction-input_frames) to (save_prediction+output_frames) in a .npy file"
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
            topic="pose",
            callback=self.pose_msg_callback,
            qos_profile=qos_profile,
        )
        self.subscription  # prevent unused variable warning

        # create publisher
        self.publisher = self.create_publisher(
            msg_type=PoseSeq, topic="pose_seq", qos_profile=QoSProfile(depth=10)
        )

        # create timer for processing
        self.processor_framerate = self.get_parameter("processor_framerate").value
        self.frame_interval = 1.0 / self.processor_framerate
        self.processor_timer = self.create_timer(
            self.frame_interval, self.process_frames_callback
        )

        # initialize config file and checkpoint
        self.config_file = os.path.expanduser(self.get_parameter("config_file").value)
        self.checkpoint = os.path.expanduser(self.get_parameter("checkpoint").value)

        # other initializations
        self.hmp_model = self.HmpModels[self.get_parameter("hmp_model").value]
        self.processor = self.get_processor(self.hmp_model)
        self.input_frames, _ = self.processor.get_model_frames()
        self.rots = None
        self.trans = None
        self.old_total_frames = 0
        self.total_frames = 0
        self.save_prediction = self.get_parameter("save_prediction").value
        self.save_prediction_path = os.path.expanduser(
            self.get_parameter("save_prediction_path").value
        )
        self.prediction_saved = False

        # log initialization complete
        self.get_logger().info(f"Initialization complete.")

    def pose_msg_callback(self, msg: Pose):
        """
        Callback function to save Pose messages.
        """

        # increment total frames
        self.total_frames += 1

        # set body model type
        self.body_model_type = msg.body_model_type

        # create buffers if not initialized
        if self.rots is None or self.trans is None:
            self.rots = np.zeros((self.input_frames, msg.num_joints, 3))
            self.trans = np.zeros((self.input_frames, 1, 3))

        # shift the buffers back by one
        self.rots = np.roll(self.rots, -1, axis=0)
        self.trans = np.roll(self.trans, -1, axis=0)

        # update last buffer element
        self.rots[-1, :, :] = np.array(msg.rots.tolist()).reshape(msg.num_joints, 3)
        self.trans[-1, :, :] = np.array([msg.trans.x, msg.trans.y, msg.trans.z])

    def process_frames_callback(self):
        """
        Timer callback function to process the received frames and publish a PoseSeq message.
        """

        # check if the buffers are full
        if self.total_frames < self.input_frames:
            return

        # check if the total frames have changed
        if self.total_frames == self.old_total_frames:
            return
        self.old_total_frames = self.total_frames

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

        if process_fps < self.processor_framerate:
            self.get_logger().warning(
                f"Processor is running slower ({process_fps:.1f}fps) than the set framerate ({self.processor_framerate:.1f}fps)"
            )

        # TODO: publish the prediction

        # save prediction according to the save_prediction parameter
        if (
            self.save_prediction > self.input_frames
            and self.total_frames >= self.save_prediction
            and not self.prediction_saved
        ):
            self.save_prediction_npy(predicted_rots)
            self.prediction_saved = True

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

        # check if the config_file and checkpoint exist
        if not os.path.exists(self.config_file) and hmp_model != self.HmpModels.ZERO:
            self.get_logger().error(
                f"{hmp_model.name} config file not found: {self.config_file}"
            )
            sys.exit()
        if not os.path.exists(self.checkpoint) and hmp_model != self.HmpModels.ZERO:
            self.get_logger().error(
                f"{hmp_model.name} checkpoint file not found: {self.checkpoint}"
            )
            sys.exit()

        # load the correct processor
        self.get_logger().info(f"Loading {hmp_model.name} model")

        processors = {
            self.HmpModels.DMGNN: DmgnnProcessor,
            self.HmpModels.HRI: HriProcessor,
            self.HmpModels.PVRED: PvredProcessor,
            self.HmpModels.ZERO: ZeroVelocityProcessor,
        }

        try:
            return processors[hmp_model](
                config_file_path=self.config_file,
                checkpoint_file_path=self.checkpoint,
            )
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
        saved_sequence: np.ndarray = np.concatenate((self.rots, predicted_rots), axis=0)

        # create the save directory if it does not exist
        os.makedirs(self.save_prediction_path, exist_ok=True)

        # set the save path
        filename = f"{self.hmp_model.name}_{self.body_model_type}.npy"
        save_path = os.path.join(self.save_prediction_path, filename)

        # save the sequence
        np.save(save_path, saved_sequence)
        sequence_start = self.total_frames - self.input_frames
        sequence_end = sequence_start + saved_sequence.shape[0]
        self.get_logger().warning(
            f"""Saved sequence [{sequence_start}:{self.total_frames}->{sequence_end}] to {save_path}"""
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
