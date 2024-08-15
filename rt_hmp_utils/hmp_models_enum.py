from enum import Enum
from typing import Type
import warnings

from .model_processors import BaseProcessor, ZeroVelocityProcessor

try:
    from .hmp_models.DMGNN.real_time.dmgnn_rt_processor import DmgnnProcessor
except ImportError:
    warnings.warn("DMGNN submodule not available")
    DmgnnProcessor = None
try:
    from .hmp_models.HRI.real_time.hri_rt_processor import HriProcessor
except ImportError:
    warnings.warn("HRI submodule not available")
    HriProcessor = None
try:
    from .hmp_models.PVRED.real_time.pvred_rt_processor import PvredProcessor
except ImportError:
    warnings.warn("PVRED submodule not available")
    PvredProcessor = None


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
        processor = processors[self]

        if processor is None:
            raise ImportError(f"{self} submodule not available")

        return processor
