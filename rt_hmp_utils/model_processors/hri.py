# processor for the hri model.

import numpy as np
from typing import Optional
from .base_processor import BaseProcessor

import os
import yaml
import argparse
import torch
import math
from ..hmp_models.HRI.model.AttModel import AttModel
from hmp_utils import ForwardKinematics, SmplConstants


class HriProcessor(BaseProcessor):

    def __init__(
        self,
        config_file_path: str,
    ) -> None:

        # Load the config file
        with open(config_file_path, "r") as f:
            yaml_args = yaml.safe_load(f)

        # Parse the arguments
        self.args = argparse.Namespace(**yaml_args)

        # Initialize the model
        self.model = AttModel(
            in_features=len(self.args.dim_used),
            kernel_size=self.args.kernel_size,
            d_model=self.args.d_model,
            num_stage=self.args.num_stage,
            dct_n=self.args.dct_n,
        )

        # Use DataParallel for amass (necessary because of the checkpoint format)
        if self.args.body_model_type == "smpl":
            self.model = torch.nn.DataParallel(self.model)

        # Move model to GPU
        self.model.cuda()

        # Load the checkpoint
        self.args.checkpoint = os.path.expanduser(
            os.path.join(self.args.checkpoint_dir, self.args.checkpoint_file)
        )
        if not os.path.exists(self.args.checkpoint):
            raise FileNotFoundError(
                f"Checkpoint file not found: {self.args.checkpoint}"
            )
        checkpoint = torch.load(self.args.checkpoint)
        self.model.load_state_dict(checkpoint["state_dict"])

        # Use 'module' for amass (needed because of DataParallel)
        if self.args.body_model_type == "smpl":
            self.model = self.model.module

        # Set the model to evaluation mode
        self.model.eval()

        # TODO: test this
        # compile model if the available GPU supports it
        if torch.cuda.get_device_capability()[0] >= 7:
            self.model = torch.compile(self.model)

        # Convert dim_used list to numpy array
        self.dim_used = np.array(self.args.dim_used)

        # Calculate output size of the model
        self.out_net = self.args.dct_n - self.args.kernel_size

        # Calculate the number of iterations
        self.itera = math.ceil(self.args.output_n / self.out_net)

        if self.args.body_model_type == "smpl":
            # Forward kinematic processor
            self.fk_processor = ForwardKinematics(
                SmplConstants.OFFSETS, SmplConstants.PARENTS
            )
            self.fk_processor.set_body_model_type(SmplConstants.BODY_MODEL_TYPE)

    def process(
        self,
        body_model_type: str,
        rots: np.ndarray,
        trans: Optional[np.ndarray] = None,
    ) -> tuple[np.ndarray, Optional[np.ndarray]]:

        # check that the body model type is consistent with the model's type
        if body_model_type != self.args.body_model_type:
            raise Exception(
                f"Body model type '{body_model_type}' does not match the model's type '{self.args.body_model_type}'."
            )

        # check number of input frames
        if rots.shape[0] != self.args.input_n:
            raise ValueError(
                f"The number of input frames ({rots.shape[0]}) does not match the value in the config file ({self.args.input_n})."
            )

        # preliminary operations, different for the various model types
        if self.args.body_model_type == "h36m":
            # add translation to reach 99 dim
            if trans is None:
                trans = np.zeros([rots.shape[0], 1, 3])
            model_input = np.concatenate([trans, rots], axis=1)
        elif self.args.body_model_type == "smpl":
            # apply forward kinematic
            model_input = self.fk_processor.compute_fk(rots, apply_root_rotation=True)
            # multiply by 1000 to convert to mm
            model_input *= 1000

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
                output_n=self.out_net,
                itera=self.itera,
            )

            # take only the last out_net frames from each iteration, the resulting shape is (1, out_net, itera, len(dim_used))
            model_output = model_output[:, self.args.kernel_size :]

            # transpose out_net and itera dimensions, then reshape to (1, itera * out_net, len(dim_used))
            model_output = model_output.transpose(1, 2).reshape(
                [1, self.out_net * self.itera, -1]
            )

            # take only the first output_n frames, the resulting shape is (1, output_n, len(dim_used))
            model_output = model_output[:, : self.args.output_n]

            # create the output tensor, the shape is (1, output_n, joints * 3)
            prediction = torch.zeros(
                [1, self.args.output_n, num_joints * 3], dtype=torch.float32
            ).cuda()

            # fill the prediction tensor with the model output
            prediction[:, :, self.dim_used] = model_output

            # reshape to (frames, joints, 3) and convert to numpy
            prediction = (
                prediction.reshape([self.args.output_n, num_joints, 3]).cpu().numpy()
            )

        # final operations, different for the various model types
        if self.args.body_model_type == "h36m":
            # remove translation
            prediction = prediction[:, 1:]
        elif self.args.body_model_type == "smpl":
            # divide by 1000 to convert back to m
            prediction /= 1000

        return prediction, None

    def get_model_frames(self) -> tuple[int, int]:
        return self.args.input_n, self.args.output_n
