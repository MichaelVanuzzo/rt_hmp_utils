import os
import traceback
import numpy as np

from .base_processor import BaseProcessor
from .hmp_models import HmpModels


class HumanMotionPredictor:
    """
    Human Motion Predictor class that initializes the processor for the given HMP model.
    This class is responsible for processing the input rotations and translations and returning the output rotations
    and translations.
    """

    def __init__(self, hmp_model: HmpModels, hmp_model_config_file_path: str, apply_root_rotation: bool = True):
        """
        Initialize the HumanMotionPredictor with the specified HMP model and its configuration file.
        ---
        ### Args:
        - `hmp_model` (HmpModels): HMP model to use, available options are defined in the HmpModels enum.
        - `hmp_model_config_file_path` (str): Path to the configuration file for the HMP model.
        - `apply_root_rotation` (bool): Whether root rotation is applied by position-space processors.
        """

        self._hmp_model = hmp_model
        self._config_file = os.path.expanduser(hmp_model_config_file_path)
        self._processor = self._get_processor(self._hmp_model)
        self._processor.set_apply_root_rotation(bool(apply_root_rotation))

    def hmp_processing_callback(self, input_rots: np.ndarray, input_trans: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """
        Process the input pose sequence and return predicted rotations and translations.
        """

        output_rots, output_trans = self._processor.process(input_rots, input_trans)
        # use zero velocity for predicted trans if the model doesn't provide them
        if output_trans is None:
            output_trans = np.tile(input_trans[-1], (output_rots.shape[0], 1, 1))

        return output_rots, output_trans

    def get_processor(self) -> BaseProcessor:
        """
        Return the processor for the HMP model.

        ---
        ### Returns:
        - `processor` (BaseProcessor): Processor for the HMP model.
        """
        return self._processor

    def _get_processor(self, hmp_model: HmpModels) -> BaseProcessor:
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
            error_msg = f"Invalid HMP model: {hmp_model.name}"
            print(error_msg)
            raise RuntimeError(error_msg)

        # check if the config_file exists
        if not os.path.exists(self._config_file):
            error_msg = f"Config file not found: {self._config_file}"
            print(error_msg)
            raise FileNotFoundError(error_msg)

        # load the processor
        try:
            return hmp_model.get_processor()(self._config_file)
        except Exception as e:
            error_msg = f"Error loading processor for {hmp_model.name}: {e}"
            print(error_msg)
            traceback.print_exc()
            raise RuntimeError(error_msg)
