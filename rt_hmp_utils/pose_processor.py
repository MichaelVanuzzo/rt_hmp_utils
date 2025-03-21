# This Python file uses the following encoding: utf-8

import rclpy
import rclpy.time
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor as PD
from rclpy.parameter import Parameter

import os, sys, time
import traceback
import numpy as np
from scipy.interpolate import interp1d
from typing import Optional
from rt_hmp_interfaces.msg import HumanPose, HumanPoseSeq
from hiros_skeleton_msgs.msg import SkeletonGroup, Skeleton
from tf2_ros import TransformBroadcaster
from hmp_utils import (
    ForwardKinematics,
    H36MConstants,
    SmplConstants,
    BodyConstants,
)

from .model_processors import BaseProcessor
from .hmp_models_enum import HmpModels
from .xsens_to_smpl import XSensToSmpl

BODY_CONSTANTS_MAP = {"smpl": SmplConstants, "h36m": H36MConstants}


class PoseProcessor(Node):
    """
    ROS2 node to process HumanPose messages.
    """

    def __init__(self):
        super().__init__("pose_processor")
        self.get_logger().info(f"Node pose_processor started")

        # declare parameters
        self.declare_parameters(
            namespace="",
            parameters=[
                (
                    "human_pose_input_topic",
                    "",
                    PD(
                        description="input topic for HumanPose messages",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (
                    "predicted_skeletons_output_topic",
                    "",
                    PD(
                        description="output topic for SkeletonGroup messages with the predicted skeletons",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (
                    "predicted_human_pose_sequence_output_topic",
                    "",
                    PD(
                        description="output topic for HumanPoseSeq messages with the predicted human poses",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (
                    "publish_skeletons_tfs",
                    False,
                    PD(
                        description="publish the tfs of the predicted skeletons",
                        type=Parameter.Type.BOOL.value,
                    ),
                ),
                (
                    "starting_predicted_skeletons_id",
                    1000,
                    PD(
                        description="starting id for the predicted skeletons corresponding to the first current frame",
                        type=Parameter.Type.INTEGER.value,
                    ),
                ),
                (
                    "publish_current_pose",
                    True,
                    PD(
                        description="publish the current pose in the predicted_skeletons_output_topic and predicted_human_pose_sequence_output_topic",
                        type=Parameter.Type.BOOL.value,
                    ),
                ),
                (
                    "processor_framerate",
                    25,
                    PD(
                        description="framerate at which the processor runs",
                        type=Parameter.Type.INTEGER.value,
                    ),
                ),
                (
                    "max_input_framerate",
                    150,
                    PD(
                        description="the real input framerate must not be higher than this value. Don't exagerate as this introduces some overhead",
                        type=Parameter.Type.INTEGER.value,
                    ),
                ),
                (
                    "resample_tolerance_percentage",
                    1.0,
                    PD(
                        description="percentual tolerance for resampling the data to match the model_input_framerate: if input data is within the tolerance it won't be resampled. 0.0 to disable resampling.",
                        type=Parameter.Type.DOUBLE.value,
                    ),
                ),
                (
                    "hmp_model",
                    "ZERO",
                    PD(
                        description=f"hmp model to use among {[model.name for model in HmpModels]}",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (
                    "hmp_model_config_file_path",
                    "",
                    PD(
                        description="path to the config file for the selected hmp model",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (
                    "apply_root_trans",
                    True,
                    PD(
                        description="don't add the model's output trans to the output keypoints",
                        type=Parameter.Type.BOOL.value,
                    ),
                ),
                (
                    "apply_root_rotation",
                    True,
                    PD(
                        description="apply the root rotation to the forward kinematic",
                        type=Parameter.Type.BOOL.value,
                    ),
                ),
                (
                    "indices_to_publish",
                    [],
                    PD(
                        description="list of indices of the prediction to publish. If empty, all the predictions will be published",
                        type=Parameter.Type.INTEGER_ARRAY.value,
                    ),
                ),
            ],
        )

        # create subscription
        human_pose_input_topic = self.get_parameter("human_pose_input_topic").value
        self._human_pose_subscriber = self.create_subscription(HumanPose, human_pose_input_topic, self.human_pose_msg_callback, 10)

        # create publishers
        predicted_skeletons_output_topic = self.get_parameter("predicted_skeletons_output_topic").value
        self._predicted_skeletons_publisher = self.create_publisher(SkeletonGroup, predicted_skeletons_output_topic, 10)
        self._starting_predicted_skeletons_id = self.get_parameter("starting_predicted_skeletons_id").value
        self._publish_current_pose = self.get_parameter("publish_current_pose").value
        predicted_human_pose_sequence_output_topic = self.get_parameter("predicted_human_pose_sequence_output_topic").value
        if predicted_human_pose_sequence_output_topic:
            self._predicted_human_pose_sequence_publisher = self.create_publisher(HumanPoseSeq, predicted_human_pose_sequence_output_topic, 10)
        else:
            self._predicted_human_pose_sequence_publisher = None
        self._publish_skeletons_tfs = self.get_parameter("publish_skeletons_tfs").value
        if self._publish_skeletons_tfs:
            self._tf_broadcaster = TransformBroadcaster(self)

        # create timer for processing
        self._processor_framerate = self.get_parameter("processor_framerate").value
        self._processor_timer = self.create_timer(1.0 / self._processor_framerate, self.hmp_processing_callback)

        # processor initialization
        self._hmp_model = HmpModels[self.get_parameter("hmp_model").value]
        self._config_file = os.path.expanduser(self.get_parameter("hmp_model_config_file_path").value)
        self._processor = self.get_processor(self._hmp_model)
        self._model_framerate = self._processor.get_framerate()
        self._input_frames, self._output_frames = self._processor.get_model_frames()
        self._body_model_type = self._processor.get_body_model_type()

        try:
            self._body_constants: BodyConstants = BODY_CONSTANTS_MAP[self._body_model_type]
        except KeyError:
            raise ValueError(f"Unknown body model type: {self._body_model_type}")

        # set resampling-related parameters
        self._max_framerate = self.get_parameter("max_input_framerate").value
        max_frame_rate_factor = int(np.ceil(self._max_framerate / self._model_framerate))
        self._input_frame_period_ns = 1e9 / self._model_framerate
        self._input_timespan_ns = self._input_frames * self._input_frame_period_ns
        self._array_input_frame_periods_ns = np.full(self._input_frames * max_frame_rate_factor, self._input_frame_period_ns)
        self._resample_tolerance_percentage = self.get_parameter("resample_tolerance_percentage").value

        # output skeleton parameters
        self._apply_root_trans = self.get_parameter("apply_root_trans").value
        self._apply_root_rotation = self.get_parameter("apply_root_rotation").value
        self._indices_to_publish = self.get_parameter("indices_to_publish").value
        if not self._indices_to_publish:
            self._indices_to_publish = list(range(self._output_frames))

        # forward kinematic initialization
        self._skip_forward_kinematic = self._processor.forward_kinematic_in_process()
        if not self._skip_forward_kinematic:
            self._fk_processor = ForwardKinematics(self._body_constants.OFFSETS, self._body_constants.PARENTS)
            self._fk_processor.set_body_model_type(self._body_constants.BODY_MODEL_TYPE)

        # buffers initialization
        self._num_joints = self._body_constants.NUM_KEYPOINTS
        self._buffer_size = self._input_frames * max_frame_rate_factor
        self._rots = np.zeros((self._buffer_size, self._num_joints, 3), dtype=np.float32)  # [frames, joints, features]
        self._trans = np.zeros((self._buffer_size, 1, 3), dtype=np.float32)  # [frames, 1, features]
        self._msg_times_ns = np.zeros((self._buffer_size), dtype=np.int64)  # [frames]
        self._msg_frame = ""
        self._buffer_idx = 0
        self._buffer_full = False
        self._new_frames = 0

        # log initialization complete
        self.get_logger().info(f"Initialization complete.")

    def human_pose_msg_callback(self, msg: HumanPose):
        """
        Callback function to save HumanPose messages.
        """
        # check if the received msg is of the correct body model type
        if msg.body_model_type != self._body_model_type:
            self.get_logger().error(f"Received body model type '{msg.body_model_type}' does not match the loaded model's type '{self._body_model_type}'.")
            return
        # check if the received msg has the correct number of joints
        if msg.num_joints != self._num_joints:
            self.get_logger().error(f"Received number of joints ({msg.num_joints}) does not match the expected number of joints ({self._num_joints}).")
            return

        # save the received msg to the buffers
        self._rots[self._buffer_idx] = np.array(msg.rots, dtype=np.float32).reshape(self._num_joints, 3)
        self._trans[self._buffer_idx] = np.array([msg.trans.x, msg.trans.y, msg.trans.z], dtype=np.float32)
        self._msg_times_ns[self._buffer_idx] = msg.header.stamp.sec * int(1e9) + msg.header.stamp.nanosec
        if msg.header.frame_id != self._msg_frame:
            self._msg_frame = msg.header.frame_id

        # update the buffer index and the number of new frames
        self._buffer_idx = (self._buffer_idx + 1) % self._buffer_size
        if not self._buffer_full and self._buffer_idx == 0:
            self._buffer_full = True
        self._new_frames += 1

    def get_seq_from_buffer(self, data_array):
        """Convert circular buffer data to sequential order."""
        if not self._buffer_full:
            # Buffer hasn't wrapped yet so return only the filled portion
            return data_array[: self._buffer_idx]
        else:
            # Buffer has wrapped so return the data in sequential order
            return np.concatenate([data_array[self._buffer_idx :], data_array[: self._buffer_idx]])

    def hmp_processing_callback(self):
        """
        Timer callback function to process the received frames and publish a SkeletonGroup message.
        """

        # check if there are enough new frames to process
        if self._new_frames < self._input_frames:
            return
        self._new_frames = self._input_frames - 1

        # resample the data if needed, keep the original if not
        input_rots, input_trans = self.get_input_rots_trans()
        if input_rots is None or input_trans is None:
            # the time window of the arrived frames is not wide enough
            return

        # process the buffers with the hmp model
        start_time_ns = time.time_ns()
        try:
            output_rots, output_trans = self._processor.process(input_rots, input_trans)
            # use zero velocity for predicted trans if the model doesn't provide them
            if output_trans is None:
                output_trans = np.tile(input_trans[-1], (self._output_frames, 1))
        except Exception as e:
            self.get_logger().error(f"{e}: {traceback.format_exc()}")
            return
        end_time_ns = time.time_ns()
        process_time_ms = (end_time_ns - start_time_ns) / 1e6
        process_fps = 1e3 / process_time_ms

        self.get_logger().info(f"Processing time: {process_time_ms:.3f} ms, Processing FPS: {process_fps:.1f} fps")
        if process_fps < self._processor_framerate:
            self.get_logger().warning(f"Processing is too slow! Achieved: {process_fps:.1f} fps, Required: {self._processor_framerate:.1f} fps")

        # publish the prediction
        if self._publish_current_pose:
            self.publish_prediction(output_rots, output_trans, last_rot=input_rots[-1], last_tran=input_trans[-1])
        else:
            self.publish_prediction(output_rots, output_trans)

    def get_processor(self, hmp_model: HmpModels) -> BaseProcessor:
        """
        Return the correct HMP model processor. Throws an error if the model is not recognized
        or the config files is not found.

        ---
        ### Args:
        - `hmp_model` (HmpModels): HMP model to use, available options are defined in the HmpModels enum.

        ---
        ### Returns:
        - `processor` (BaseProcessor): Processor for the given HMP model.
        """

        # check if the model is recognized
        if hmp_model not in HmpModels:
            self.get_logger().error(f"Invalid HMP model: {hmp_model.name}")
            sys.exit()

        # check if the config_file exists
        if not os.path.exists(self._config_file):
            self.get_logger().error(f"{hmp_model.name} config file not found: {self._config_file}")
            sys.exit()

        # load the processor
        self.get_logger().info(f"Loading {hmp_model.name} model")
        try:
            return hmp_model.processor()(self._config_file)
        except Exception as e:
            self.get_logger().error(f"{e}")
            sys.exit()

    def get_input_rots_trans(self) -> tuple[np.ndarray, np.ndarray]:
        """
        Resample rots and trans if the resample_tolerance_percentage is set and the data needs to be resampled.

        Otherwhise, return the original rots and trans.

        ---
        ### Returns:
        - `rots` (np.ndarray): Resampled or original rotations.
        - `trans` (np.ndarray): Resampled or original translations.
        """

        # get the rotations and translations from the buffers
        rots = self.get_seq_from_buffer(self._rots)
        trans = self.get_seq_from_buffer(self._trans)

        # check if the time window of the arrived frames is wide enough
        timestamps_buffer = self.get_seq_from_buffer(self._msg_times_ns)
        if (timestamps_buffer[-1] - timestamps_buffer[0]) < self._input_timespan_ns:
            self.get_logger().debug(
                f"Skipping this processor callback because there's not enough time between the first frame and the last: {self._input_timespan_ns/1e6}ms < {(timestamps_buffer[-1] - timestamps_buffer[0])/1e6}ms"
            )
            return None, None

        # Get indices where times are within the required time window (last input_timespan_ns)
        filtered_idxs = np.where(timestamps_buffer >= timestamps_buffer[-1] - self._input_timespan_ns - self._input_frame_period_ns)[0]
        # Filter the timestamps_buffer
        timestamps_buffer = timestamps_buffer[filtered_idxs]
        # Sort the data by time
        sorted_idxs = np.argsort(timestamps_buffer)
        timestamps_buffer = timestamps_buffer[sorted_idxs]
        rots = rots[filtered_idxs][sorted_idxs]
        trans = trans[filtered_idxs][sorted_idxs]

        # resample the data if the resample_tolerance_percentage is set and it is necessary
        if self._resample_tolerance_percentage > 0:
            # get the time deltas
            input_timestamp_deltas_ns = np.diff(timestamps_buffer)
            # check if the data should be resampled
            if not np.allclose(
                input_timestamp_deltas_ns,
                self._array_input_frame_periods_ns[: input_timestamp_deltas_ns.shape[0]],
                rtol=self._resample_tolerance_percentage / 100,
            ):
                # create the time arrays for the resampling
                resampling_timestamps = np.arange(
                    timestamps_buffer[-1] - self._input_frame_period_ns * (self._input_frames - 1),
                    timestamps_buffer[-1] + self._input_frame_period_ns,
                    self._input_frame_period_ns,
                )
                # resample the rots and trans
                rots = self.resample_array(rots, timestamps_buffer, resampling_timestamps)
                trans = self.resample_array(trans, timestamps_buffer, resampling_timestamps)

        return rots[-self._input_frames :], trans[-self._input_frames :]

    def resample_array(
        self,
        array: np.ndarray,
        input_times: np.ndarray,
        output_times: np.ndarray,
    ) -> np.ndarray:
        """
        Resample the given array using `scipy.interpolate: interp1d` to get the values at the desired times.

        ---
        ### Args:
        - `array` (np.ndarray): Array to resample.
        - `input_times` (np.ndarray): Original times of the array.
        - `output_times` (np.ndarray): Desired times to resample the array.

        ---
        ### Returns:
        - `resampled_array` (np.ndarray): Resampled array with the same shape as the original array.
        """

        input_shape = array.shape
        interp_array = array.reshape(input_shape[0], -1)

        interp_func = interp1d(
            input_times,
            interp_array,
            axis=0,
            kind="linear",
            fill_value="extrapolate",
        )

        return interp_func(output_times).reshape(-1, *input_shape[1:])

    def publish_prediction(
        self, rots: np.ndarray, trans: Optional[np.ndarray] = None, last_rot: Optional[np.ndarray] = None, last_tran: Optional[np.ndarray] = None
    ) -> None:
        """
        Publish the predicted rots and trans as a SkeletonGroup message.

        ---
        ### Args:
        - `rots` (np.ndarray): Predicted rotations.
        - `trans` (np.ndarray): Optional predicted translations. It's set to an array of zeros of shape (output_frames, 1, 3) if missing or None.
        - `last_rot` (np.ndarray): Last received rotations.
        - `last_trans` (np.ndarray): Last received translations
        """

        # set trans to zero if it is None or if the ignore flag is set
        if trans is None or not self._apply_root_trans:
            trans = np.zeros((self._output_frames, 1, 3))

        # get the keypoints positions by applying the forward kinematic
        if self._skip_forward_kinematic:
            keypoints = rots + np.repeat(trans, self._num_joints, axis=1)
        else:
            keypoints = self._fk_processor.compute_fk(
                rots,
                root_translation=trans,
                apply_root_rotation=self._apply_root_rotation,
            )

        # use the last message time as the time for the SkeletonGroup message
        last_msg_time = rclpy.time.Time(seconds=int(self._msg_times_ns[-1] / 1e9), nanoseconds=int(self._msg_times_ns[-1] % 1e9))

        # iterate over the keypoints to create the SkeletonGroup message
        skeleton_group = SkeletonGroup()
        skeleton_group.header.stamp = last_msg_time.to_msg()
        skeleton_group.header.frame_id = self._msg_frame
        if self._predicted_human_pose_sequence_publisher is not None:
            human_pose_seq = HumanPoseSeq()
            human_pose_seq.header.stamp = last_msg_time.to_msg()
            human_pose_seq.header.frame_id = self._msg_frame
            human_pose_seq.framerate = self._model_framerate
        if last_rot is not None:
            skeleton_group.skeletons.append(
                self.create_skeleton(
                    keypoints=self._fk_processor.compute_fk(
                        last_rot,
                        root_translation=last_tran,
                        apply_root_rotation=self._apply_root_rotation,
                    ),
                    rots=last_rot,
                    src_time=last_msg_time,
                    skeleton_id=self._starting_predicted_skeletons_id,
                )
            )
            if self._predicted_human_pose_sequence_publisher is not None:
                human_pose_seq.poses.append(
                    self.create_human_pose(
                        rot=last_rot,
                        tran=last_tran,
                        msg_time=last_msg_time,
                    )
                )

        for idx in range(keypoints.shape[0]):
            # check if the index is in the indices_to_publish list
            if idx not in self._indices_to_publish:
                continue

            pose_time = last_msg_time + rclpy.time.Duration(nanoseconds=(idx + 1) * self._input_frame_period_ns)

            # create the Skeleton message for the i-th frame
            skeleton_group.skeletons.append(
                self.create_skeleton(
                    keypoints=keypoints[idx],
                    rots=rots[idx],
                    src_time=pose_time,
                    skeleton_id=self._starting_predicted_skeletons_id + idx + 1,
                )
            )

            # create the HumanPoseSeq message
            if self._predicted_human_pose_sequence_publisher is not None:
                human_pose_seq.poses.append(
                    self.create_human_pose(
                        rot=rots[idx],
                        tran=trans[idx],
                        msg_time=pose_time,
                    )
                )

        # publish the SkeletonGroup message
        self._predicted_skeletons_publisher.publish(skeleton_group)

        # publish the HumanPoseSeq message
        if self._predicted_human_pose_sequence_publisher is not None:
            self._predicted_human_pose_sequence_publisher.publish(human_pose_seq)

    def create_skeleton(self, keypoints: np.ndarray, rots: np.ndarray, src_time: rclpy.time.Time, skeleton_id: int) -> Skeleton:
        """
        Create a Skeleton message with the given keypoints and rotations.

        ---
        ### Args:
        - `keypoints` (np.ndarray): Keypoints of the skeleton with shape (num_joints, 3).
        - `rots` (np.ndarray): Rotations of the skeleton with shape (num_joints, 3).
        - `src_time` (rclpy.time.Time): Time of the source message.
        - `skeleton_id` (int): Id of the skeleton.

        ---
        ### Returns:
        - `skeleton` (Skeleton): Skeleton message with the given keypoints and rotations.
        """
        skeleton = Skeleton()
        skeleton.id = skeleton_id
        skeleton.src_time = src_time.to_msg()
        skeleton.src_frame = self._msg_frame

        skeleton = XSensToSmpl.add_skeleton_markers(skeleton, keypoints, rots, SmplConstants.JOINT_NAMES, is_smpl=True)
        skeleton = XSensToSmpl.add_skeleton_links(skeleton, SmplConstants.PARENTS)

        skeleton.bounding_box.center.pose.position = XSensToSmpl.compute_points_centroid([marker.center.pose.position for marker in skeleton.markers])
        return skeleton

    def create_human_pose(self, rot: np.ndarray, tran: np.ndarray, msg_time: rclpy.time.Time) -> HumanPose:
        """
        Create a HumanPose message with the given rotation and translation.

        ---
        ### Args:
        - `rot` (np.ndarray): Rotation of the human pose with shape (num_joints, 3).
        - `tran` (np.ndarray): Translation of the human pose with shape (1, 3).
        - `msg_time` (rclpy.time.Time): Time of the message.

        ---
        ### Returns:
        - `pose` (HumanPose): HumanPose message with the given rotation and translation.
        """
        pose = HumanPose()
        pose.header.stamp = msg_time.to_msg()
        pose.header.frame_id = self._msg_frame
        pose.body_model_type = self._body_model_type
        pose.num_joints = self._num_joints
        pose.rots = rot.flatten().tolist()
        if tran is not None:
            pose.trans.x = tran.flatten()[0]
            pose.trans.y = tran.flatten()[1]
            pose.trans.z = tran.flatten()[2]
        return pose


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
