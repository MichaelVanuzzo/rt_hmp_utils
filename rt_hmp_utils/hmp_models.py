from enum import Enum
from typing import Type
import warnings

from .base_processor import BaseProcessor
from .hmp_processors.ZERO.zero_velocity_rt_processor import ZeroVelocityProcessor

try:
    from .hmp_processors.DMGNN.real_time.dmgnn_rt_processor import DmgnnProcessor
except ImportError:
    warnings.warn("DMGNN submodule not available")
    DmgnnProcessor = None
try:
    from .hmp_processors.HRI.real_time.hri_rt_processor import HriProcessor
except ImportError:
    warnings.warn("HRI submodule not available")
    HriProcessor = None
try:
    from .hmp_processors.PVRED.real_time.pvred_rt_processor import PvredProcessor
except ImportError:
    warnings.warn("PVRED submodule not available")
    PvredProcessor = None


class HmpModels(Enum):
    DMGNN = "DMGNN"
    HRI = "HRI"
    PVRED = "PVRED"
    ZERO = "ZERO"

    def get_processor(self) -> Type[BaseProcessor]:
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
