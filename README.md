# rt_hmp_utils
This is a ROS2 package to run in real-time the `Human Motion Prediction (HMP)` models.
There are two nodes in this package:
- `pose_publisher`: this node publishes to the `pose` topic the poses read from a dataset like `h36m` or `amass`.
- `pose_processor`: this node subscribes to the `pose` topic and processes the poses to predict the future ones.

### Implemented HMP models
- [DMGNN](https://github.com/Human-Pose-Forecasting/DMGNN)
- [HRI](https://github.com/Human-Pose-Forecasting/HisRepItself)
- [PVRED](https://github.com/Human-Pose-Forecasting/PVRED)
- Zero-Velocity

### Contents
- [Dependencies](#dependencies)
- [Getting started](#getting-started)
- [Running](#running)
- [Adding a new HMP model](#adding-a-new-hmp-model)
- [Nodes Parameters](#nodes-parameters)

## Dependencies
Follow these [instructions](https://github.com/Human-Pose-Forecasting/hmp_utils#package-install) to install `hmp_utils`.

## Getting started
Assuming your ROS2 workspace is located at `~/rt_ws`, follow these steps:

### 1. Go to your workspace src folder:
```bash
cd ~/rt_ws/src
```

### 2. Clone the `rt_hmp_interfaces` package:
```bash
git clone git@github.com:Human-Pose-Forecasting/rt_hmp_interfaces.git
```

### 3. Clone this package:
```bash
git clone git@github.com:Human-Pose-Forecasting/rt_hmp_utils.git
```

### 4. Clone and initialize the submodules:
```bash
git submodule update --init --recursive
```

### 5. Return to the workspace root folder:
```bash
cd ~/rt_ws
```

### 6. Build all packages:
```bash
colcon build --symlink-install
```

## Running
Set the appropriate parameters in the launch files (config files, checkpoints, datasets path, etc.) and follow these steps:

(changing `<pose_processor>` and `<pose_publisher>` with the corresponding launch files names)

### 1. Open two terminals and source the workspace in both:
```bash
source ~/rt_ws/install/setup.bash
```

### 2. Run the following command in the first terminal:
```bash
ros2 launch rt_hmp_utils <pose_processor>
```

### 3. Run the following command in the second terminal:
```bash
ros2 launch rt_hmp_utils <pose_publisher>
```

## Adding a new HMP model
To add a new HMP model, follow these steps:

1. Add the submodule in the folder `rt_hmp_utils/hmp_models`.

2. In the submodule you need to create the processor class which must inherit from the `BaseProcessor (rt_hmp_utils/model_processors/base_processor.py)`.

3. Import the new processor in the `rt_hmp_utils/hmp_models_enum.py` file and add the enum value.

4. Create a new launch file in the `launch` folder.

5. Update this README section [Implemented HMP models](#implemented-hmp-models) with the new model.

## Nodes Parameters
### pose_publisher
| Parameter      | Description                            | Type    | Default       |
| -------------- | -------------------------------------- | ------- | ------------- |
| `framerate`    | Fps for pose publishing                | INTEGER | 25            |
| `resample`     | Resample mocap data to match framerate | BOOL    | False         |
| `dataset`      | Dataset to read the poses from         | STRING  | `h36m`        |
| `dataset_path` | Absolute path of the dataset folder    | STRING  | `~/datasets/` |

### pose_processor
| Parameter              | Description                                                      | Type         | Default         |
| ---------------------- | ---------------------------------------------------------------- | ------------ | --------------- |
| `processor_framerate`  | Framerate at which the processor runs                            | INTEGER      | 10              |
| `input_framerate`      | Framerate at which the data is expected to be received           | INTEGER      | 25              |
| `resample_tolerance`   | % tolerance for resampling the data to match the input_framerate | DOUBLE       | 0.0             |
| `hmp_model`            | HMP model to use                                                 | STRING       | `PVRED`         |
| `config_file`          | Path to the config file of the HMP model                         | STRING       | `""`            |
| `output_scale_factor`  | Scale factor to apply to the output keypoints                    | DOUBLE       | 1.0             |
| `output_offset`        | [x, y, z] distances between each output skeleton                 | DOUBLE_ARRAY | [0.3, 0.0, 0.0] |
| `ignore_output_trans`  | Don't add the model's output trans to the output keypoints       | BOOL         | True            |
| `save_prediction`      | If set, a prediction will be saved from this frame               | INTEGER      | -1              |
| `save_prediction_path` | Directory where the prediction will be saved                     | STRING       | `""`            |