# processor for the dmgnn model.

import numpy as np
from typing import Optional
from .base_processor import BaseProcessor


class DmgnnProcessor(BaseProcessor):
    def __init__(self) -> None:
        """
        Initialize the DMGNN model's processor.
        """

        pass

    def process(
        self,
        rots: np.ndarray,
        trans: Optional[np.ndarray] = None,
    ) -> tuple[np.ndarray, Optional[np.ndarray]]:
        pass
