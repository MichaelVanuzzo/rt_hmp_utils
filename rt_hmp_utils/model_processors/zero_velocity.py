# processor for the zero-velocity model.

import sys
import numpy as np
from typing import Optional
from .base_processor import BaseProcessor


class ZeroVelocityProcessor(BaseProcessor):
    def __init__(self, prediction_frames: int) -> None:
        """
        Initialize the ZERO-velocity model's processor.

        ---
        ### Args:
        - `prediction_frames` (int): Number of frames to predict.
        """

        self.prediction_frames = prediction_frames

    def process(
        self,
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
