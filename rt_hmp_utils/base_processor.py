# base class for the other processor classes

import numpy as np
from typing import Optional
from abc import ABC, abstractmethod

from hmp_utils import BodyModelType


class BaseProcessor(ABC):

    @abstractmethod
    def __init__(
        self,
        config_file_path: str,
    ) -> None:
        """
        Initialize the model's processor.

        ---
        ### Args:
        - `config_file_path` (str): path to the config file.
        """
        pass

    @abstractmethod
    def process(
        self,
        rots: np.ndarray,
        trans: Optional[np.ndarray] = None,
    ) -> tuple[np.ndarray, Optional[np.ndarray]]:
        """
        Process the given frames to get the predicted frames using an HMP model.

        ---
        ### Args:
        - `rots` (np.ndarray): array of shape (num_frames, num_joints, 3) representing the rotations of each joint.
        - `trans` (np.ndarray): optional array of shape (num_frames, 1, 3) representing the translations.

        ---
        ### Returns:
        - `predicted_rots`, `predicted_trans` (tuple[np.ndarray, Optional[np.ndarray]]):
            Predicted rotations and translations if `trans` was provided and the model supports it.
        """
        pass

    @abstractmethod
    def get_framerate(self) -> int:
        """
        Get the framerate of the model.

        ---
        ### Returns:
        - `framerate` (int): Framerate of the model.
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

    @abstractmethod
    def get_body_model_type(self) -> BodyModelType:
        """
        Get the body model type of the model.

        ---
        ### Returns:
        - `body_model_type` (BodyModelType): Body model type of the model, defined in the BodyModelType enum.
        """
        pass

    @abstractmethod
    def forward_kinematic_in_process(self) -> bool:
        """
        Returns if the forward kinematic is applied in the process method according to the model settings.

        ---
        ### Returns:
        - True if the forward kinematic is applied, False otherwise.
        """
        pass
