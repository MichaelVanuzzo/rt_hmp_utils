# processor for the hri model.

import numpy as np
from typing import Optional
from .base_processor import BaseProcessor

import sys
import yaml
import argparse
import torch
import math
from ..hmp_models.HRI.model.AttModel import AttModel


class HriProcessor(BaseProcessor):

    def __init__(
        self,
        past_frames: int,
        prediction_frames: int,
        config_file_path: str,
        checkpoint_file_path: str,
    ) -> None:

        # NOTE: this is the first version of hri processor and is meant for h36m only

        # Load the config file
        with open(config_file_path, "r") as f:
            yaml_args = yaml.safe_load(f)

        # Parse the arguments
        self.args = argparse.Namespace(**yaml_args)

        # check that input_n and output_n are consistent with the ROS parameters
        if self.args.input_n != past_frames:
            sys.exit(
                "The input_n parameter in the config file must match the past_frames parameter."
            )
        if self.args.output_n != prediction_frames:
            sys.exit(
                "The output_n parameter in the config file must match the prediction_frames parameter."
            )

        # Initialize the model
        self.model = AttModel(
            in_features=self.args.in_features,
            kernel_size=self.args.kernel_size,
            d_model=self.args.d_model,
            num_stage=self.args.num_stage,
            dct_n=self.args.dct_n,
        )
        self.model.cuda()
        self.model.eval()

        # Load the checkpoint
        checkpoint = torch.load(checkpoint_file_path)
        self.model.load_state_dict(checkpoint["state_dict"])

        self.dim_used = np.array(
            [
                6,
                7,
                8,
                9,
                12,
                13,
                14,
                15,
                21,
                22,
                23,
                24,
                27,
                28,
                29,
                30,
                36,
                37,
                38,
                39,
                40,
                41,
                42,
                43,
                44,
                45,
                46,
                47,
                51,
                52,
                53,
                54,
                55,
                56,
                57,
                60,
                61,
                62,
                75,
                76,
                77,
                78,
                79,
                80,
                81,
                84,
                85,
                86,
            ]
        )
        self.itera = math.ceil(self.args.output_n / self.args.kernel_size)

    def process(
        self,
        rots: np.ndarray,
        trans: Optional[np.ndarray] = None,
    ) -> tuple[np.ndarray, Optional[np.ndarray]]:

        # add translation to reach 99 dim (only h36m)
        if trans is None:
            trans = np.zeros([rots.shape[0], 1, 3])
        model_input = np.concatenate([trans, rots], axis=1)

        # get the number of joints
        num_joints = model_input.shape[1]

        # reshape to (batch_size=1, frames, joints * 3)
        model_input = model_input.reshape([1, self.args.input_n, num_joints * 3])

        with torch.no_grad():
            # convert to torch tensor
            model_input = torch.tensor(model_input, dtype=torch.float32).cuda()

            # take only the dimensions used by the model, the resulting shape is (1, frames, len(dim_used))
            model_input = model_input[:, :, self.dim_used]

            # use the model, the output shape is (1, dct_n, itera, len(dim_used))
            model_output: torch.Tensor = self.model(
                model_input,
                input_n=self.args.input_n,
                output_n=self.args.kernel_size,
                itera=self.itera,
            )

            # take only the last kernel_size frames from each iteration, the resulting shape is (1, kernel_size, itera, len(dim_used))
            model_output = model_output[:, self.args.kernel_size :]

            # transpose dct_n and itera dimensions, then reshape to (1, itera * kernel_size, len(dim_used))
            model_output = model_output.transpose(1, 2).reshape(
                [1, self.args.kernel_size * self.itera, -1]
            )

            # take only the first output_n frames, the resulting shape is (1, output_n, len(dim_used))
            model_output = model_output[:, : self.args.output_n]

            # create the output tensor, the shape is (1, output_n, joints * 3)
            predicted_rots = torch.zeros(
                [1, self.args.output_n, num_joints * 3], dtype=torch.float32
            ).cuda()

            # fill the predicted rots tensor with the model output
            predicted_rots[:, :, self.dim_used] = model_output

            # reshape to (frames, joints, 3) and convert to numpy
            predicted_rots = (
                predicted_rots.reshape([self.args.output_n, num_joints, 3])
                .cpu()
                .numpy()
            )

            # remove translation (only h36m)
            predicted_rots = predicted_rots[:, 1:]

        return predicted_rots, None
