# base class for the other processor classes

import numpy as np
from typing import Optional
from abc import ABC, abstractmethod


class BaseProcessor(ABC):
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
