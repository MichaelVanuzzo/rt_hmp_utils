from enum import Enum
from typing import Type

from .model_processors import *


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
