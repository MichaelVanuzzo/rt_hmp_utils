# rt_hmp_utils

Model-agnostic Python interface and real-time model wrappers for the [**RT-HMP**](https://github.com/MichaelVanuzzo/rt-hmp) (Real-Time Human Motion Prediction) framework.

It provides a unified `BaseProcessor` abstraction, an enum registry (`HmpModels`), and the `HumanMotionPredictor` entry point used by the ROS 2 `rt_human_motion_predictor` C++ node (via `pybind11`) or standalone Python scripts.

## Supported Models

| Enum (`HmpModels`) | Processor | Submodule | Output space (`forward_kinematic_in_process()`) |
| :--- | :--- | :--- | :--- |
| `ZERO` | `ZeroVelocityProcessor` | Built-in (`ZERO/`) | Joint rotations (`False`) |
| `DMGNN` | `DmgnnProcessor` | [`rt-hmp-dmgnn`](https://github.com/MichaelVanuzzo/rt-hmp-dmgnn) | Joint rotations (`False`) |
| `PVRED` | `PvredProcessor` | [`rt-hmp-pvred`](https://github.com/MichaelVanuzzo/rt-hmp-pvred) | Joint rotations (`False`) |
| `HRI` | `HriProcessor` | [`rt-hmp-hri`](https://github.com/MichaelVanuzzo/rt-hmp-hri) | 3D joint positions (`True` for SMPL) |
| `AUXFORMER` | `AuxformerProcessor` | [`rt-hmp-auxformer`](https://github.com/MichaelVanuzzo/rt-hmp-auxformer) | 3D joint positions (`True` for SMPL) |

## Dependencies

- Python `>=3.9`
- `numpy`, `torch`, `pyyaml`
- [`hmp_utils`](https://github.com/MichaelVanuzzo/hmp_utils)

## Installation

Clone `rt_hmp_utils` recursively so all model submodules are initialized, then install the package and its dependencies with `pip`:

```bash
git clone --recursive https://github.com/MichaelVanuzzo/rt_hmp_utils.git
cd rt_hmp_utils
pip install .
```

## Usage

```python
import numpy as np
from rt_hmp_utils import HmpModels, HumanMotionPredictor

predictor = HumanMotionPredictor(
    hmp_model=HmpModels.HRI,
    hmp_model_config_file_path="/path/to/config_amass_25.yaml",
    apply_root_rotation=True,
)

# Input: 50 frames x 24 SMPL joints (axis-angle) + root translation
rots = np.zeros((50, 24, 3), dtype=np.float64)
trans = np.zeros((50, 1, 3), dtype=np.float64)

pred_rots_or_pos, pred_trans = predictor.hmp_processing_callback(rots, trans)
```

For position-space models (`HRI`, `AUXFORMER`), `apply_root_rotation` controls whether the predicted 3D pose is rotated into the world frame using the pelvis orientation of the last observed frame.

## Configuration & Pre-trained Weights

Each model submodule contains YAML configuration templates under `real_time/`, while `ZERO/` provides ready-to-use templates (`config_amass.yaml`, `config_h36m.yaml`).

Pre-trained model weights are **not** included in this repository. See the main [**RT-HMP repository**](https://github.com/MichaelVanuzzo/rt-hmp) for instructions on how to request access to the checkpoints used in the paper.

## Citation

If you use this package or the RT-HMP framework, please cite:

```bibtex
@article{vanuzzo2026rthmp,
  title   = {RT-HMP: A Modular and Extensible Framework for Real-Time Human Motion Prediction},
  author  = {Vanuzzo, Michael and Amadio, Fabio and Guidolin, Mattia and Ivaldi, Serena and Reggiani, Monica},
  journal = {IEEE Robotics and Automation Letters},
  volume  = {11},
  number  = {11},
  pages   = {13207--13214},
  month   = {nov},
  year    = {2026},
  doi     = {10.1109/LRA.2026.3737043}
}
```

## License

`rt_hmp_utils` is released under the GNU Affero General Public License v3.0 (AGPL-3.0) — see [LICENSE](LICENSE). The model submodules under `rt_hmp_utils/hmp_processors/` retain their respective upstream licenses and attributions (see each submodule's `README.md` and `LICENSE`).
