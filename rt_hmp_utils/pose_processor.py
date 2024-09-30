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
from hiros_skeleton_msgs.msg import SkeletonGroup, Skeleton, Marker, Link
from geometry_msgs.msg import Point, Quaternion
from hmp_utils import (
    ForwardKinematics,
    H36MConstants,
    SmplConstants,
    BodyConstants,
    RotConverter,
)

from .model_processors import BaseProcessor
from .hmp_models_enum import HmpModels

# enable colorized output for ROS2
os.environ["RCUTILS_COLORIZED_OUTPUT"] = "1"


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
                    "input_topic",
                    "pose",
                    PD(
                        description="input topic for HumanPose messages",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (
                    "output_topic",
                    "skeleton_group",
                    PD(
                        description="output topic for SkeletonGroup messages",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (
                    "processor_framerate",
                    10,
                    PD(
                        description="framerate at which the processor runs",
                        type=Parameter.Type.INTEGER.value,
                    ),
                ),
                (
                    "model_input_framerate",
                    25,
                    PD(
                        description="framerate at which the model expects the input data",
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
                    "resample_tolerance",
                    0.0,
                    PD(
                        description="percentual tolerance for resampling the data to match the model_input_framerate: if input data is within the tolerance it won't be resampled. 0.0 to disable resampling.",
                        type=Parameter.Type.DOUBLE.value,
                    ),
                ),
                (
                    "hmp_model",
                    "PVRED",
                    PD(
                        description=f"hmp model to use among {[model.name for model in HmpModels]}",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (
                    "config_file",
                    "",
                    PD(
                        description="path to the config file",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (
                    "output_scale_factor",
                    1.0,
                    PD(
                        description="scale factor to apply to the output keypoints. Omit this parameter or use 1.0 for no scaling.",
                        type=Parameter.Type.DOUBLE.value,
                    ),
                ),
                (
                    "skeleton_offset",
                    [0.0, 0.0, 0.0],
                    PD(
                        description="[x, y, z] distances between each output skeleton. Omit this parameter or use [0.0, 0.0, 0.0] for no offset.",
                        type=Parameter.Type.DOUBLE_ARRAY.value,
                    ),
                ),
                (
                    "fixed_offset",
                    [0.0, 0.0, 0.0],
                    PD(
                        description="[x, y, z] fixed offset added to each output skeleton. Omit this parameter or use [0.0, 0.0, 0.0] for no offset.",
                        type=Parameter.Type.DOUBLE_ARRAY.value,
                    ),
                ),
                (
                    "ignore_output_trans",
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
                    "axis_order",
                    "xyz",
                    PD(
                        description="order of the output axis, one of [xyz, yzx, zxy] (right-handed coordinate system). Omit this parameter or use 'xyz' for the default order.",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (  # using -999 as a default value to publish all indices since empty lists are not allowed
                    "indices_to_publish",
                    [-999],
                    PD(
                        description="list of indices of the prediction to publish. Use [-999] to publish all indices.",
                        type=Parameter.Type.INTEGER_ARRAY.value,
                    ),
                ),
                (
                    "save_prediction",
                    -1,
                    PD(
                        description="if set, a prediction will be saved from (save_prediction-input_frames) to (save_prediction+output_frames) in a .npy file",
                        type=Parameter.Type.INTEGER.value,
                    ),
                ),
                (
                    "save_prediction_path",
                    "",
                    PD(
                        description="directory where the prediction will be saved if save_prediction is set",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
                (
                    "stats_path",
                    "",
                    PD(
                        description="directory where the statistics will be saved",
                        type=Parameter.Type.STRING.value,
                    ),
                ),
            ],
        )

        # create subscription
        input_topic = self.get_parameter("input_topic").value
        self.subscription = self.create_subscription(
            HumanPose, input_topic, self.pose_msg_callback, 10
        )

        # create publisher
        output_topic = self.get_parameter("output_topic").value
        self.publisher = self.create_publisher(SkeletonGroup, output_topic, 10)
        self.pose_seq_publisher = self.create_publisher(HumanPoseSeq, "pose_seq", 10)

        # create timer for processing
        self.processor_framerate = self.get_parameter("processor_framerate").value
        self.frame_interval = 1.0 / self.processor_framerate
        self.processor_timer = self.create_timer(self.frame_interval, self.process_frames_callback)

        # processor initialization
        self.config_file = os.path.expanduser(self.get_parameter("config_file").value)
        self.hmp_model = HmpModels[self.get_parameter("hmp_model").value]
        self.processor = self.get_processor(self.hmp_model)
        self.input_frames, self.output_frames = self.processor.get_model_frames()
        self.body_model_type = self.processor.get_body_model_type()
        self.body_costants = SmplConstants if self.body_model_type == "smpl" else H36MConstants

        # set resampling-related parameters
        self.model_input_framerate = self.get_parameter("model_input_framerate").value
        self.max_input_framerate = self.get_parameter("max_input_framerate").value
        max_hz_multiplier = int(
            np.ceil(self.max_input_framerate / self.model_input_framerate)
        )
        self.input_interval_ns = 1e9 / self.model_input_framerate
        self.input_interval_ns_array = np.full(
            self.input_frames * max_hz_multiplier, self.input_interval_ns
        )
        self.resample_tolerance = self.get_parameter("resample_tolerance").value

        # output visualization parameters
        self.output_scale_factor = self.get_parameter("output_scale_factor").value
        self.skeleton_offset = np.array(self.get_parameter("skeleton_offset").value)
        self.fixed_offset = np.array(self.get_parameter("fixed_offset").value)
        self.ignore_output_trans = self.get_parameter("ignore_output_trans").value
        self.apply_root_rotation = self.get_parameter("apply_root_rotation").value
        self.axis_order: str = self.get_parameter("axis_order").value.lower()
        if self.axis_order not in ["xyz", "yzx", "zxy"]:
            self.get_logger().error(
                f"Invalid axis order: {self.axis_order}. Use one among [xyz, yzx, zxy]."
            )
            sys.exit()
        self.axis_order_direct = [self.axis_order.index(axis) for axis in "xyz"]
        self.axis_order_reverse = ["xyz".index(axis) for axis in self.axis_order]
        self.indices_to_publish = self.get_parameter("indices_to_publish").value
        if self.indices_to_publish == [-999]:
            self.indices_to_publish = list(range(self.output_frames))

        # save prediction initialization
        self.save_prediction = self.get_parameter("save_prediction").value
        self.save_prediction_path = os.path.expanduser(self.get_parameter("save_prediction_path").value)
        self.prediction_saved = False

        # forward kinematic initialization
        self.fk_processor = ForwardKinematics(self.body_costants.OFFSETS, self.body_costants.PARENTS)
        self.fk_processor.set_body_model_type(self.body_costants.BODY_MODEL_TYPE)
        self.skip_forward_kinematic = self.processor.forward_kinematic_in_process()

        # buffers initialization
        self.num_joints = self.body_costants.NUM_KEYPOINTS
        self.rots = np.zeros(
            (self.input_frames * max_hz_multiplier, self.num_joints, 3)
        )
        self.trans = np.zeros((self.input_frames * max_hz_multiplier, 1, 3))
        self.msg_times = np.zeros(
            self.input_frames * max_hz_multiplier,
            dtype=np.dtype([("seconds", "int64"), ("nanoseconds", "int32")]),
        )

        # total frames initialization
        self.old_total_frames = 0
        self.total_frames = 0

        # statistics initialization
        self.process_times = []
        self.stats_path = os.path.expanduser(self.get_parameter("stats_path").value)
        if self.stats_path != "":
            os.makedirs(self.stats_path, exist_ok=True)
            self.stats_timer = self.create_timer(1.0, self.save_stats)

        # log initialization complete
        self.get_logger().info(f"Initialization complete.")

    def pose_msg_callback(self, msg: HumanPose):
        """
        Callback function to save HumanPose messages.
        """

        # check if the received msg is of the correct body model type
        if msg.body_model_type != self.body_model_type:
            self.get_logger().error(f"Received body model type '{msg.body_model_type}' does not match the loaded model's type '{self.body_model_type}'.")
            return

        # check if the received msg has the correct number of joints
        if msg.num_joints != self.num_joints:
            self.get_logger().error(f"Received number of joints ({msg.num_joints}) does not match the expected number of joints ({self.num_joints}).")
            return

        # increment total frames
        self.total_frames += 1

        # shift the buffers back by one
        self.rots = np.roll(self.rots, -1, axis=0)
        self.trans = np.roll(self.trans, -1, axis=0)
        self.msg_times = np.roll(self.msg_times, -1)

        # update last buffer element
        self.rots[-1, :, :] = np.array(msg.rots.tolist()).reshape(self.num_joints, 3)
        self.trans[-1, :, :] = np.array([msg.trans.x, msg.trans.y, msg.trans.z])
        self.msg_times[-1] = msg.header.stamp.sec, msg.header.stamp.nanosec

    def process_frames_callback(self):
        """
        Timer callback function to process the received frames and publish a SkeletonGroup message.
        """

        # check if the buffers are full
        if self.total_frames < self.input_frames:
            return

        # check if the total frames have changed
        if self.total_frames == self.old_total_frames:
            return
        self.old_total_frames = self.total_frames

        # resample the data if needed, keep the original if not
        rots, trans = self.resample_if_needed()
        if rots is None or trans is None:
            # the time window of the arrived frames is not wide enough
            return

        # process the buffers with the hmp model
        start_time = time.time()
        try:
            predicted_rots, predicted_trans = self.processor.process(rots, trans)
            # use zero velocity for predicted trans if the model doesn't provide them
            if predicted_trans is None:
                last_frame_trans = np.expand_dims(trans[-1], axis=0)
                predicted_trans = np.repeat(
                    last_frame_trans, self.output_frames, axis=0
                )
        except Exception as e:
            self.get_logger().error(f"{e}: {traceback.format_exc()}")
            return
        end_time = time.time()
        process_time = (end_time - start_time) * 1000
        process_fps = 1000 / process_time

        self.get_logger().debug(f"[{process_time:.0f}ms|{process_fps:.1f}fps] Predicted rots: {predicted_rots.shape}")
        self.process_times.append(process_time)

        if self.total_frames % self.processor_framerate == 0:
            self.get_logger().info(f"{self.total_frames} frames processed")

        if process_fps < self.processor_framerate:
            self.get_logger().warning(f"Processor is running slower ({process_fps:.1f}fps) than the set framerate ({self.processor_framerate:.1f}fps)")

        last_pose = HumanPose()
        last_pose.header.stamp = rclpy.time.Time(
            seconds=self.msg_times[-1]["seconds"],
            nanoseconds=self.msg_times[-1]["nanoseconds"],
        ).to_msg()
        last_pose.header.frame_id = "world"
        last_pose.body_model_type = self.body_model_type
        last_pose.num_joints = rots.shape[1]
        last_pose.rots = rots[-1, :, :].flatten().tolist()

        # publish the prediction
        self.publish_prediction(predicted_rots, predicted_trans, last_pose)

        # save prediction according to the save_prediction parameter
        if self.save_prediction > self.input_frames and self.total_frames >= self.save_prediction and not self.prediction_saved:
            self.save_prediction_npy(predicted_rots)
            self.prediction_saved = True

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
        if not os.path.exists(self.config_file):
            self.get_logger().error(f"{hmp_model.name} config file not found: {self.config_file}")
            sys.exit()

        # load the processor
        self.get_logger().info(f"Loading {hmp_model.name} model")
        try:
            return hmp_model.processor()(self.config_file)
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
        self.get_logger().warning(f"""Saved sequence [{sequence_start}:{self.total_frames}->{sequence_end}] to {save_path}""")

    def resample_if_needed(self) -> tuple[np.ndarray, np.ndarray]:
        """
        Resample rots and trans if the resample_tolerance is set and the data needs to be resampled.

        Otherwhise, return the original rots and trans.

        ---
        ### Returns:
        - `rots` (np.ndarray): Resampled or original rotations.
        - `trans` (np.ndarray): Resampled or original translations.
        """

        # set the last input_frames of rots and trans in the local variables
        rots = self.rots[-self.input_frames :]
        trans = self.trans[-self.input_frames :]

        # resample the data if the resample_tolerance is set and it is necessary
        if self.resample_tolerance > 0:

            # check if the time window of the arrived frames is wide enough
            time_interval = np.timedelta64(
                int(self.input_frames / self.model_input_framerate * 1e9), "ns"
            )
            times = self.get_times()
            time_diff = times[-1] - times[0]
            if time_diff < time_interval:
                self.get_logger().debug(
                    f"Skipping this processor callback because there's not enough time between the first frame and the last: {time_diff}<{time_interval}"
                )
                return None, None

            # Keep only the times within the last time_interval
            times = times[times >= (times[-1] - time_interval)]

            # get the time deltas
            delta_times = np.diff(times).astype(np.float64)

            # check if the data should be resampled
            if not np.allclose(
                delta_times,
                self.input_interval_ns_array[-delta_times.shape[0] :],
                rtol=self.resample_tolerance / 100,
            ):
                start_time = time.time()

                # create the time arrays for the resampling
                original_times, new_times = self.create_time_arrays(delta_times)

                # resample the rots and trans
                rots = self.resample_array(
                    self.rots[-original_times.shape[0] :], original_times, new_times
                )
                trans = self.resample_array(
                    self.trans[-original_times.shape[0] :], original_times, new_times
                )

                end_time = time.time()
                resampling_time = (end_time - start_time) * 1000

                self.get_logger().debug(
                    f"Resampling the data to match the input framerate (resampling time: {resampling_time:.2f}ms)"
                )

                # NOTE: uncomment to save the resampled and original data
                # np.savez(
                #     os.path.join(self.save_prediction_path, "resampling.npz"),
                #     rots=self.rots[-original_times.shape[0] :],
                #     resampled_rots=rots,
                #     original_times=original_times,
                #     resampled_times=new_times,
                # )
        return rots, trans

    def get_times(self) -> np.ndarray[np.timedelta64]:
        """
        Get the times as np.timedelta64 from the self.msg_times buffer.

        ---
        ### Returns:
        - `times` (np.ndarray): Array of times of type np.timedelta64.
        """

        # Get the times from the msg_times buffer
        times = np.array(
            [
                np.timedelta64(self.msg_times[i]["seconds"], "s")
                + np.timedelta64(self.msg_times[i]["nanoseconds"], "ns")
                for i in range(self.msg_times.shape[0])
            ]
        )
        # Filter out zero times
        times = times[times != np.timedelta64(0, "ns")]
        return times

    def create_time_arrays(
        self,
        delta_times: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray]:
        """
        Create the time arrays for the resampling.

        ---
        ### Args:
        - `delta_times` (np.ndarray): Time deltas between the messages.

        ---
        ### Returns:
        - `original_times` (np.ndarray): Time array of the actual times.
        - `new_times` (np.ndarray): Time array of the desired times.
        """

        # Create the actual time array
        original_times = np.cumsum(delta_times)

        # Create the desired time array:
        # - it has self.input_frames elements
        # - each element is self.input_interval_ns bigger then the previous
        # - the last element is the same as the last element of the original_times
        last_time = original_times[-1]
        new_times = np.arange(
            last_time - self.input_interval_ns * (self.input_frames - 1),
            last_time + self.input_interval_ns,
            self.input_interval_ns,
        )

        return original_times, new_times

    def resample_array(
        self,
        array: np.ndarray,
        original_times: np.ndarray,
        new_times: np.ndarray,
    ) -> np.ndarray:
        """
        Resample the given array using `scipy.interpolate: interp1d` to get the values at the desired times.

        ---
        ### Args:
        - `array` (np.ndarray): Array to resample.
        - `original_times` (np.ndarray): Original times of the array.
        - `new_times` (np.ndarray): Desired times to resample the array.

        ---
        ### Returns:
        - `resampled_array` (np.ndarray): Resampled array with the same shape as the original array.
        """

        # Save original shape
        original_shape = array.shape

        # Flatten the array
        array_reshaped = array.reshape(original_shape[0], -1)

        # Create the interpolator function
        interp_func = interp1d(
            original_times,
            array_reshaped,
            axis=0,
            kind="linear",
            fill_value="extrapolate",
        )

        # Get the new array values
        resampled_array: np.ndarray = interp_func(new_times)

        # Reshape back to the original shape except for first dimension
        resampled_array = resampled_array.reshape(-1, *original_shape[1:])

        return resampled_array

    def publish_prediction(
        self,
        rots: np.ndarray,
        trans: Optional[np.ndarray] = None,
        last_pose: Optional[HumanPose] = None,
    ) -> None:
        """
        Publish the predicted rots and trans as a SkeletonGroup message.

        ---
        ### Args:
        - `rots` (np.ndarray): Predicted rotations.
        - `trans` (np.ndarray): Optional predicted translations. It's set to an array of zeros of shape (output_frames, 1, 3) if missing or None.
        """

        # set trans to zero if it is None or if the ignore flag is set
        if trans is None or self.ignore_output_trans:
            trans = np.zeros((self.output_frames, 1, 3))

        # array with the offsets for each frame and joint
        offsets = np.zeros((self.output_frames, 1, 3))
        # divide the skeleton_offset by the scale_factor to compensate the scaling of the keypoints
        skeleton_offset = self.skeleton_offset / self.output_scale_factor
        # divide the fixed_offset by the scale_factor to compensate the scaling of the keypoints
        fixed_offset = self.fixed_offset / self.output_scale_factor
        # set the offsets for each frame
        for i in range(self.output_frames):
            # multiply by 2 the fixed_offset to compensate the shift to center
            offsets[i, 0, :] = i * skeleton_offset + fixed_offset * 2
        # shift the offsets to center the visualization
        offsets -= offsets[-1] / 2
        # add the offsets to trans
        trans += offsets

        # change axis order for trans
        trans = trans[:, :, self.axis_order_reverse]

        # get the keypoints positions by applying the forward kinematic
        if self.skip_forward_kinematic:
            keypoints = rots + np.repeat(trans, self.num_joints, axis=1)
        else:
            keypoints = self.fk_processor.compute_fk(
                rots,
                root_translation=trans,
                apply_root_rotation=self.apply_root_rotation,
            )

        # scale the keypoints
        keypoints *= self.output_scale_factor

        # get the rots in quaternion notation
        quat_rots = RotConverter.aa2quat(rots)

        # use the last message time as the time for the SkeletonGroup message
        last_msg_time = rclpy.time.Time(
            seconds=self.msg_times[-1]["seconds"],
            nanoseconds=self.msg_times[-1]["nanoseconds"],
        )

        human_pose_seq = HumanPoseSeq()
        if last_pose is not None:
            human_pose_seq.poses.append(last_pose)

        # iterate over the keypoints to create the SkeletonGroup message
        skeleton_group = SkeletonGroup()
        skeleton_group.header.stamp = last_msg_time.to_msg()
        skeleton_group.header.frame_id = "world"
        for i in range(keypoints.shape[0]):
            # check if the index is in the indices_to_publish list
            if i not in self.indices_to_publish:
                continue

            # create the Skeleton message for the i-th frame
            skeleton = Skeleton()
            skeleton.id = i
            skeleton.src_time = (last_msg_time + rclpy.time.Duration(nanoseconds=i * self.input_interval_ns)).to_msg()
            skeleton.src_frame = "world"
            skeleton.max_markers = keypoints.shape[1]
            skeleton.max_links = keypoints.shape[1] - 1
            for j in range(keypoints.shape[1]):
                # create the Marker message for the j-th keypoint
                marker = self.create_marker(
                    body_costants=self.body_costants,
                    id=j,
                    position=keypoints[i, j, :],
                )
                # add the marker to the skeleton
                skeleton.markers.append(marker)

                # create the Link message for the j-th keypoint
                if j == 0:
                    # skip the link for the root joint
                    continue
                link = self.create_link(
                    body_costants=self.body_costants,
                    id=j,
                    rotation=quat_rots[i, j, :],
                )
                # add the link to the skeleton
                skeleton.links.append(link)
            # set the bounding box center to the pelvis position
            pelvis_position = skeleton.markers[0].center.pose.position
            skeleton.bounding_box.center.pose.position = pelvis_position
            # add the skeleton to the skeleton group
            skeleton_group.skeletons.append(skeleton)

            human_pose = HumanPose()
            human_pose.header.stamp = (last_msg_time + rclpy.time.Duration(nanoseconds=i * self.input_interval_ns)).to_msg()
            human_pose.header.frame_id = "world"
            human_pose.body_model_type = self.body_model_type
            human_pose.num_joints = keypoints.shape[1]
            human_pose.rots = rots[i, :, :].flatten().tolist()
            human_pose_seq.poses.append(human_pose)

        # publish the SkeletonGroup message
        self.publisher.publish(skeleton_group)
        # publish the HumanPoseSeq message
        self.pose_seq_publisher.publish(human_pose_seq)

    def create_marker(
        self,
        body_costants: BodyConstants,
        id: int,
        position: np.ndarray,
    ) -> Marker:
        """
        Create a Marker message with the given id and position.

        ---
        ### Args:
        - `id` (int): Id of the marker.
        - `position` (np.ndarray): Position of the marker with shape (3,).

        ---
        ### Returns:
        - `marker` (Marker): Marker message with the given id and position.
        """

        marker = Marker()
        marker.id = id
        marker.name = body_costants.JOINT_NAMES[id]
        center_position = Point()
        center_position.x, center_position.y, center_position.z = position[
            self.axis_order_direct
        ]
        marker.center.pose.position = center_position
        return marker

    def create_link(
        self,
        body_costants: BodyConstants,
        id: int,
        rotation: np.ndarray,
    ) -> Link:
        """
        Create a Link message with the given id and rotation.

        ---
        ### Args:
        - `id` (int): Id of the link.
        - `rotation` (np.ndarray): Rotation of the link in quaternion notation (x,y,z,w).

        ---
        ### Returns:
        - `link` (Link): Link message with the given id and rotation.
        """

        link = Link()
        link.id = id
        link.name = body_costants.JOINT_NAMES[id]
        link.child_marker = id
        link.parent_marker = body_costants.PARENTS[id]
        orientation = Quaternion()
        orientation.x, orientation.y, orientation.z, orientation.w = rotation
        link.center.pose.orientation = orientation
        return link

    def save_stats(self):
        """
        Save various statistics.
        """

        filename = f"{self.hmp_model.name}_{self.body_model_type}_stats.npy"
        save_path = os.path.join(self.stats_path, filename)
        np.save(save_path, self.process_times)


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
