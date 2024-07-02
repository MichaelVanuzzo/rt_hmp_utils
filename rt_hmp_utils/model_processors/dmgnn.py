# processor for the dmgnn model.

import numpy as np
from typing import Optional
from .base_processor import BaseProcessor


class DmgnnProcessor(BaseProcessor):

    def __init__(
        self,
        config_file_path: str,
        checkpoint_file_path: str,
    ) -> None:
        pass

    def process(
        self,
        body_model_type: str,
        rots: np.ndarray,
        trans: Optional[np.ndarray] = None,
    ) -> tuple[np.ndarray, Optional[np.ndarray]]:
        pass

    def get_model_frames(self) -> tuple[int, int]:
        pass
