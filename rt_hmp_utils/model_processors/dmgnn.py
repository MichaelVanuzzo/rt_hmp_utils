# processor for the dmgnn model.

import numpy as np
from typing import Optional
from .base_processor import BaseProcessor

import os, sys
import yaml
import argparse
import torch
from collections import OrderedDict
from ..hmp_models.DMGNN.unique_net.net.model import Model

class DmgnnProcessor(BaseProcessor):

    def __init__(
        self,
        config_file_path: str,
    ) -> None:

        # Load the config file
        with open(config_file_path, "r") as f:
            yaml_args = yaml.safe_load(f)

        # Parse the arguments
        self.args = argparse.Namespace(**yaml_args)

        # Set the body model type
        layout = self.args.model_args["graph_args_j"]["layout"]
        if layout == "h36m":
            self.body_model_type = "h36m"
        elif layout == "amass":
            self.body_model_type = "smpl"
        else:
            raise NotImplementedError(f"Invalid body model type: {layout}")

        # Set the available GPUs
        gpus = (
            [self.args.device]
            if isinstance(self.args.device, int)
            else list(self.args.device)
        )
        os.environ["CUDA_VISIBLE_DEVICES"] = ",".join(list(map(str, gpus)))
        self.gpus = list(range(len(gpus)))

        # Load the model
        self.model = Model(**self.args.model_args)

        # TODO: check if this is necessary
        # Initialize the weights
        self.model.apply(self.__weights_init)

        self.__parameters_init()

        # Load the weights
        weights: OrderedDict[str, torch.Tensor] = torch.load(
            os.path.expanduser(self.args.weights)
        )

        # Remove the "module." prefix from the keys if present (created by DataParallel)
        weights = OrderedDict(
            [[k.split("module.")[-1], v.cuda()] for k, v in weights.items()]
        )

        # Load the weights into the model
        self.model.load_state_dict(weights)

        # Move the model to the GPU
        self.model = self.model.cuda()

        # If using multiple GPUs then use DataParallel
        if len(self.gpus) > 1:
            self.model = torch.nn.DataParallel(self.model, device_ids=self.gpus)

        # Set the model to evaluation mode
        self.model.eval()

    def __parameters_init(self):
        """
        Initialize various parameters, see: recognition.py->REC_processor->load_model
        """
        self.layout = self.args.model_args["graph_args_j"]["layout"]
        if self.layout == "h36m":
            V, W, U = 20, 10, 5
        elif self.layout == "amass":
            V, W, U = 24, 10, 5

        off_diag = {}
        self.relrec = {}
        self.relsend = {}
        for key, dim in zip(["joint", "part", "body"], [V, W, U]):
            off_diag[key] = np.ones([dim, dim]) - np.eye(dim, dim)
            self.relrec[key] = torch.FloatTensor(
                np.array(
                    self.__encode_onehot(np.where(off_diag[key])[1]), dtype=np.float32
                )
            ).cuda()
            self.relsend[key] = torch.FloatTensor(
                np.array(
                    self.__encode_onehot(np.where(off_diag[key])[0]), dtype=np.float32
                )
            ).cuda()

    @staticmethod
    def __weights_init(m):
        """
        Initialize the weights of the model, see: recognition.py->weights_init
        """
        classname = m.__class__.__name__
        if classname.find("Conv1d") != -1:
            m.weight.data.normal_(0.0, 0.02)
            if m.bias is not None:
                m.bias.data.fill_(0)
        elif classname.find("Conv2d") != -1:
            m.weight.data.normal_(0.0, 0.02)
            if m.bias is not None:
                m.bias.data.fill_(0)
        elif classname.find("BatchNorm") != -1:
            m.weight.data.normal_(1.0, 0.02)
            m.bias.data.fill_(0)

    @staticmethod
    def __encode_onehot(labels):
        """
        Encode the labels as one-hot vectors, see: data_tools.py->encode_onehot
        """
        classes = set(labels)
        classes_dict = {
            c: np.identity(len(classes))[i, :] for i, c in enumerate(classes)
        }
        labels_onehot = np.array(list(map(classes_dict.get, labels)), dtype=np.int32)
        return labels_onehot

    def process(
        self,
        body_model_type: str,
        rots: np.ndarray,
        trans: Optional[np.ndarray] = None,
    ) -> tuple[np.ndarray, Optional[np.ndarray]]:

        # check that the body model type is consistent with the model's type
        if body_model_type != self.body_model_type:
            raise Exception(
                f"Body model type '{body_model_type}' does not match the model's type '{self.body_model_type}'."
            )

        # check number of input frames
        if rots.shape[0] != self.args.source_seq_len:
            raise ValueError(
                f"The number of input frames ({rots.shape[0]}) does not match the value in the config file ({self.args.source_seq_len})."
            )

    def get_model_frames(self) -> tuple[int, int]:
        return self.args.source_seq_len, self.args.target_seq_len
