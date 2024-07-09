from enum import Enum
from typing import Type

from .model_processors import BaseProcessor, ZeroVelocityProcessor
from .hmp_models.DMGNN.real_time.dmgnn_rt_processor import DmgnnProcessor
from .hmp_models.HRI.real_time.hri_rt_processor import HriProcessor
from .hmp_models.PVRED.real_time.pvred_rt_processor import PvredProcessor

class HmpModels(Enum):
    DMGNN = "DMGNN"
    HRI = "HRI"
    PVRED = "PVRED"
    ZERO = "ZERO"

    def processor(self) -> Type[BaseProcessor]:
        processors = {
            HmpModels.DMGNN: DmgnnProcessor,
            HmpModels.HRI: HriProcessor,
            HmpModels.PVRED: PvredProcessor,
            HmpModels.ZERO: ZeroVelocityProcessor,
        }
        return processors[self]
