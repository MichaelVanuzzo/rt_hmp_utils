# processor for the pvred model.

import sys
from more_itertools import last
import numpy as np
from typing import Optional
from .base_processor import BaseProcessor

import yaml
import argparse
import torch
from ..hmp_models.PVRED.model.seq2seq import EncodeDecodeModel


class PvredProcessor(BaseProcessor):
    def __init__(
        self,
        past_frames: int,
        prediction_frames: int,
        config_file_path: str,
        checkpoint_file_path: str,
    ) -> None:
        """
        Initialize the PVRED model's processor.

        ---
        ### Args:
        - `past_frames` (int): number of frames to process in the hmp model.
        - `prediction_frames` (int): number of frames to predict in the hmp model.
        - `config_file_path` (str): path to the config file.
        - `checkpoint_file_path` (str): path to the checkpoint file.
        """

        # Load the config file
        with open(config_file_path, "r") as f:
            yaml_args = yaml.safe_load(f)

        # Parse the arguments
        args = argparse.Namespace(**yaml_args)

        if args.dataset == "h36m":
            args.num_joint = args.num_joint_h36m
        elif args.dataset == "amass":
            args.num_joint = args.num_joint_amass

        # check that args.source_seq_len and args.target_seq_len are consistent with the ROS parameters
        if args.source_seq_len != past_frames:
            sys.exit(
                "The source_seq_len parameter in the config file must match the past_frames parameter."
            )
        if args.target_seq_len != prediction_frames:
            sys.exit(
                "The target_seq_len parameter in the config file must match the prediction_frames parameter."
            )

        # Save the arguments
        self.args = args
        self.past_frames = past_frames
        self.prediction_frames = prediction_frames

        # Create the model
        self.model = EncodeDecodeModel(
            3 * args.num_joint,
            args.hid_size,
            args.num_layer,
            args.rnn_unit,
            args.out_dropout,
            args.std_mask,
            args.learning_rate,
            args.step_size,
            args.gamma,
            args.source_seq_len,
            args.target_seq_len,
            residual=args.residual,
            cuda=(not args.cpu),
            veloc=args.veloc,
            loss_type=args.loss_type,
            pos_embed=args.pos_embed,
            pos_embed_dim=args.pos_embed_dim,
        )

        # Load the checkpoint
        checkpoint = torch.load(checkpoint_file_path)
        self.model.load(checkpoint)

    def process(
        self,
        rots: np.ndarray,
        trans: Optional[np.ndarray] = None,
    ) -> tuple[np.ndarray, Optional[np.ndarray]]:

        # Create the target, it is necessary for the pvred model, but the actual content is not used
        target = np.zeros((self.prediction_frames + 1, self.args.num_joint, 3))

        # Move the last frame of rots to the beginning of the target
        target[0] = rots[-1]
        rots = rots[:-1]

        with torch.no_grad():
            # Convert to torch tensors and reshape to (frame, 1, num_joint * 3)
            rots_torch = torch.tensor(rots, dtype=torch.float32).reshape(
                self.past_frames - 1, 1, self.args.num_joint * 3
            )
            target_torch = torch.tensor(target, dtype=torch.float32).reshape(
                self.prediction_frames + 1, 1, self.args.num_joint * 3
            )

            # use GPU if requested
            if not self.args.cpu:
                rots_torch = rots_torch.cuda()
                target_torch = target_torch.cuda()

            # Use the model
            predicted_rots: torch.Tensor = self.model.eval(rots_torch, target_torch)

            # reshape to (frame, num_joints, 3)
            predicted_rots = (
                predicted_rots.reshape(self.prediction_frames, self.args.num_joint, 3)
                .cpu()
                .numpy()
            )

        return predicted_rots, None
