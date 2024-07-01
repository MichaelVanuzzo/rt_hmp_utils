# processor for the zero-velocity model.

import numpy as np
from typing import Optional
from .base_processor import BaseProcessor

import yaml
import argparse

class ZeroVelocityProcessor(BaseProcessor):

    def __init__(
        self,
        past_frames: int,
        prediction_frames: int,
        config_file_path: str,
        checkpoint_file_path: str,
    ) -> None:

        # Load the config file
        with open(config_file_path, "r") as f:
            yaml_args = yaml.safe_load(f)

        # Parse the arguments
        args = argparse.Namespace(**yaml_args)

        self.prediction_frames = args.output_frames

    def process(
        self,
        body_model_type: str,
        rots: np.ndarray,
        trans: Optional[np.ndarray] = None,
    ) -> tuple[np.ndarray, Optional[np.ndarray]]:

        # get the last frame rots and trans in the shape (1, num_joints, 3)
        last_frame_rots = np.expand_dims(rots[-1], axis=0)
        last_frame_trans = np.expand_dims(trans[-1], axis=0)

        # repeat the last frame rots and trans, final shape: (prediction_frames, num_joints, 3)
        predicted_rots = np.repeat(last_frame_rots, self.prediction_frames, axis=0)
        predicted_trans = np.repeat(last_frame_trans, self.prediction_frames, axis=0)

        return predicted_rots, predicted_trans
