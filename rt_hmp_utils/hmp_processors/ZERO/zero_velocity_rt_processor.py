# processor for the zero-velocity model.

import numpy as np
from typing import Optional
from ...base_processor import BaseProcessor

import yaml
import argparse

from hmp_utils import BodyModelType


class ZeroVelocityProcessor(BaseProcessor):
    """Real-time processor for the zero-velocity baseline (repeats the last observed pose)."""

    def __init__(
        self,
        config_file_path: str,
    ) -> None:
        """
        Initialize Zero-Velocity Processor.

        Args:
            config_file_path: Path to YAML configuration file.
        """

        # Load the config file
        with open(config_file_path, "r") as f:
            yaml_args = yaml.safe_load(f)

        # Parse the arguments
        self.args = argparse.Namespace(**yaml_args)

    def process(
        self,
        rots: np.ndarray,
        trans: Optional[np.ndarray] = None,
    ) -> tuple[np.ndarray, Optional[np.ndarray]]:
        """Repeat the last observed joint rotations (and optionally root translation) over the output horizon."""

        # check number of input frames
        if rots.shape[0] != self.args.input_frames:
            raise ValueError(f"The number of input frames ({rots.shape[0]}) does not match the value in the config file ({self.args.input_frames}).")

        # get the last frame rots and trans in the shape (1, num_joints, 3)
        last_frame_rots = np.expand_dims(rots[-1], axis=0)

        # repeat the last frame rots and (optionally) trans:
        # predicted_rots (output_frames, num_joints, 3), predicted_trans (output_frames, 1, 3) or None
        predicted_rots = np.repeat(last_frame_rots, self.args.output_frames, axis=0)
        if trans is not None:
            last_frame_trans = np.expand_dims(trans[-1], axis=0)
            predicted_trans = np.repeat(last_frame_trans, self.args.output_frames, axis=0)
        else:
            predicted_trans = None

        return predicted_rots, predicted_trans

    def get_model_frames(self) -> tuple[int, int]:
        return self.args.input_frames, self.args.output_frames

    def get_framerate(self) -> int:
        return self.args.framerate

    def get_body_model_type(self) -> BodyModelType:
        if self.args.body_model_type == "h36m":
            return BodyModelType.H36M
        elif self.args.body_model_type == "smpl":
            return BodyModelType.SMPL
        else:
            raise NotImplementedError(f"Invalid body model type: {self.args.body_model_type}")

    def forward_kinematic_in_process(self) -> bool:
        return False
