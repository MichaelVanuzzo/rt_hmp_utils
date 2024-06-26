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
        ang_h36 = np.concatenate([trans, rots], axis=1)

        # get the number of joints
        num_joints = ang_h36.shape[1]

        # reshape to (batch_size, frames, joints * 3)
        ang_h36 = ang_h36.reshape([1, self.args.input_n, num_joints * 3])

        # convert to torch tensor
        ang_h36 = torch.tensor(ang_h36).float().cuda()
        ang_src = ang_h36.clone()[:, :, self.dim_used]

        # use the model
        ang_out_all = self.model(
            ang_src,
            input_n=self.args.input_n,
            output_n=self.args.kernel_size,
            itera=self.itera,
        )

        ang_out_all = (
            ang_out_all[:, self.args.kernel_size :]
            .transpose(1, 2)
            .reshape([1, self.args.kernel_size * self.itera, -1])[
                :, : self.args.output_n
            ]
        )

        ang_out = torch.zeros([1, self.args.output_n, num_joints * 3]).cuda()

        ang_out[:, :, self.dim_used] = ang_out_all

        # reshape to (frames, joints, 3) and convert to numpy
        predicted_rots = (
            ang_out.reshape([self.args.output_n, num_joints, 3]).cpu().detach().numpy()
        )

        # remove translation
        predicted_rots = predicted_rots[:, 1:]

        return predicted_rots, None
