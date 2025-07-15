import os, sys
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

    def __init__(self, hmp_model: HmpModels, hmp_model_config_file_path: str):
        """
        Initialize the HumanMotionPredictor with the specified HMP model and its configuration file.
        ---
        ### Args:
        - `hmp_model` (HmpModels): HMP model to use, available options are defined in the HmpModels enum.
        - `hmp_model_config_file_path` (str): Path to the configuration file for the HMP model.
        """

        self._hmp_model = hmp_model
        self._config_file = os.path.expanduser(hmp_model_config_file_path)
        self._processor = self._get_processor(self._hmp_model)

    def hmp_processing_callback(self, input_rots: np.ndarray, input_trans: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """
        Timer callback function to process the received frames and publish a SkeletonGroup message.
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
            print(f"Invalid HMP model: {hmp_model.name}")
            sys.exit()

        # check if the config_file exists
        if not os.path.exists(self._config_file):
            print(f"Config file not found: {self._config_file}")
            sys.exit()

        # load the processor
        try:
            return hmp_model.get_processor()(self._config_file)
        except Exception as e:
            print(f"Error loading processor for {hmp_model.name}: {e}")
            traceback.print_exc()
            sys.exit()


def main():
    pass
