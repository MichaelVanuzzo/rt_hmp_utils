# base class for the other processor classes

import numpy as np
from typing import Optional
from abc import ABC, abstractmethod


class BaseProcessor(ABC):

    @abstractmethod
    def __init__(
        self,
        config_file_path: str,
        checkpoint_file_path: str,
    ) -> None:
        """
        Initialize the model's processor.

        ---
        ### Args:
        - `config_file_path` (str): path to the config file.
        - `checkpoint_file_path` (str): path to the checkpoint file.
        """
        pass

    @abstractmethod
    def process(
        self,
        body_model_type: str,
        rots: np.ndarray,
        trans: Optional[np.ndarray] = None,
    ) -> tuple[np.ndarray, Optional[np.ndarray]]:
        """
        Process the given frames to get the predicted frames using an HMP model.

        ---
        ### Args:
        - `body_model_type` (str): body model type of the passed rots and trans.
        - `rots` (np.ndarray): array of shape (num_frames, num_joints, 3) representing the rotations of each joint.
        - `trans` (np.ndarray): optional array of shape (num_frames, 1, 3) representing the translations.

        ---
        ### Returns:
        - `predicted_rots`, `predicted_trans` (tuple[np.ndarray, Optional[np.ndarray]]):
            Predicted rotations and translations if `trans` was provided and the model supports it.
        """
        pass

    @abstractmethod
    def get_model_frames(self) -> tuple[int, int]:
        """
        Get the number of input and output frames of the model.

        ---
        ### Returns:
        - `input_frames`, `output_frames` (tuple[int, int]): Number of input and output frames of the model.
        """
        pass
