import numpy as np
from typing import Optional
from abc import ABC, abstractmethod

from hmp_utils import BodyModelType


class BaseProcessor(ABC):
    """Abstract base class for real-time HMP model processors."""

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
        - `predicted_poses`, `predicted_trans` (tuple[np.ndarray, Optional[np.ndarray]]):
            Predicted joint rotations (or 3D joint positions when `forward_kinematic_in_process()` is True)
            and optional predicted root translations.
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

    def set_apply_root_rotation(self, apply_root_rotation: bool) -> None:
        """
        Configure whether root rotation should be applied inside `process()` when
        `forward_kinematic_in_process()` is True. No-op for rotation-space models.

        ---
        ### Args:
        - `apply_root_rotation` (bool): Whether to apply the last observed pelvis rotation to predicted poses.
        """
        pass
