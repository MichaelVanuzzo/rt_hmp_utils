# rt_hmp_utils

This is a ROS2 package to run in real-time the `Human Motion Prediction (HMP)` models.
There are three nodes in this package:

- `pose_publisher`: this node publishes the poses read from a dataset like `h36m` or `amass` as a `HumanPose` message.
- `pose_processor`: this node subscribes to the `HumanPose` messages and processes the poses to predict the future ones. The prediction is published as a `SkeletonGroup` message, ready to be visualized in rviz2. It is also published as a `HumanPoseSeq` message to be visualized in Unity. 
- `xsens_to_smpl`: this node is used to convert a `StampedSkeleton` message to a `HumanPose` message with the smpl body type.

### Implemented HMP models

- [DMGNN](https://github.com/Human-Pose-Forecasting/DMGNN/tree/master_rt)
- [HRI](https://github.com/Human-Pose-Forecasting/HisRepItself/tree/master_rt)
- [PVRED](https://github.com/Human-Pose-Forecasting/PVRED/tree/master_rt)
- Zero-Velocity

### Contents

- [Dependencies](#dependencies)
- [Getting started](#getting-started)
- [Running](#running)
- [Visualizing the predictions](#visualizing-the-predictions)
- [Adding a new HMP model](#adding-a-new-hmp-model)
- [Nodes Parameters](#nodes-parameters)

## Dependencies

Follow these [instructions](https://github.com/Human-Pose-Forecasting/hmp_utils) to install `hmp_utils`.

## Getting started

Don't clone this repository, just follow these steps:

### 1. Download the `install.sh` script

Right-click on `install.sh` and select `Save link as...` to download the script. Or, you can click [here](https://github.com/Human-Pose-Forecasting/rt_hmp_utils/blob/master/install.sh) and in the new page you can download the `install.sh` script.

### 2. Make the script executable

```bash
chmod +x install.sh
```

### 3. Run the script

The setup script accepts as optional argument the path to the workspace. If no argument is provided, the workspace will be created at `~/rt_ws` directory.

```bash
./install.sh
```

```bash
./install.sh ~/replace/this/with/your/workspace/or/you/will/have/a/very/long/path
```

When building the workspace it's normal to get a `stderr` message for the `rt_hmp_utils` package complaining about `easy_install` command. You can ignore this message.

### 4. Install the Xsens SDK
To use the Xsens parts you need to install the Xsens SDK, click [here](https://www.movella.com/support/software-documentation) and download the MTw Awinda Software Suite for your OS.

- Instructions for Ubuntu:
    - When you choose the OS, you'll be asked to fill a form. You can put random info and then click submit to get to the download section, no need to provide your real info.
    - Download the file.
    - Extract the downloaded file.
    - Make the `mtsdk_...` script executable (your version may be different):
    ```bash
    chmod +x mtsdk_linux-x64_2022.2.sh
    ```
    - Run the script as sudo:
    ```bash
    sudo ./mtsdk_linux-x64_2022.2.sh
    ```
    - Follow the installation instructions.

If the workspace building in the `install.sh` failed because of the Xsens SDK, you can try to build the workspace again.

## Running

Set the appropriate parameters in the launch files (config files, model name, framerate, etc.) and follow these steps:

(changing `<master>` with the corresponding launch file name)

### 1. Open a terminal and source the workspace

```bash
source ~/rt_ws/install/setup.bash
```

### 2. Run the following command

```bash
ros2 launch rt_hmp_utils <master>.launch.py
```

### Example 1
Use this to run the `dmgnn` model with the `amass` dataset:

```bash
ros2 launch rt_hmp_utils master_amass_dmgnn.launch.py
```

### Example 2
Use this to run the `pvred` model with the `h36m` dataset:

```bash
ros2 launch rt_hmp_utils master_h36m_pvred.launch.py
```

### Example 3
Use this to run the `zero-velocity` model with the `xsens` systems:

```bash
ros2 launch rt_hmp_utils master_xsens_zero.launch.py
```

### Parameter examples
Set the pose_processor launch file parameters as these examples to achieve the desired behavior:

- Show all the predictions side by side without them moving around and without the root rotation:
```py
{"skeleton_offset": [0.3, 0.0, 0.0]},
{"fixed_offset": [0.0, 0.0, 1.0]},
{"ignore_output_trans": True},
{"apply_root_rotation": False},
{"axis_order": "xyz"},
{"indices_to_publish": [-999]},
```
- Show only the tenth prediction moving around and rotating the root:
```py
{"skeleton_offset": [0.0, 0.0, 0.0]},
{"fixed_offset": [0.0, 0.0, 0.0]},
{"ignore_output_trans": False},
{"apply_root_rotation": True},
{"axis_order": "xyz"},
{"indices_to_publish": [10]},
```

## Visualizing the predictions

Remember to set the appropriate parameters in the `skeleton_group_visualizer` launch file.

### 1. Open a new terminal and run RViz

```bash
rviz2
```

### 2. In RViz, adjust the parameters

- Set the `Fixed Frame` to `world`.
- Add the `MarkerArray` display and set the `Topic` to the `output_topic` chosen on the `skeleton_group_visualizer` launch file.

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
| `output_topic` | Output topic for HumanPose messages    | STRING  | `pose`        |
| `framerate`    | Fps for pose publishing                | INTEGER | 25            |
| `resample`     | Resample mocap data to match framerate | BOOL    | False         |
| `dataset`      | Dataset to read the poses from         | STRING  | `h36m`        |
| `dataset_path` | Absolute path of the dataset folder    | STRING  | `~/datasets/` |

### pose_processor

| Parameter              | Description                                                      | Type          | Default         |
| ---------------------- | ---------------------------------------------------------------- | ------------- | --------------- |
| `input_topic`          | Input topic for HumanPose messages                               | STRING        | `pose`          |
| `output_topic`         | Output topic for SkeletonGroup messages                          | STRING        | `skeleton_group`|
| `processor_framerate`  | Framerate at which the processor runs                            | INTEGER       | 10              |
| `model_input_framerate`| Framerate at which the model expects the input data              | INTEGER       | 25              |
| `max_input_framerate`  | The real input framerate must not be higher than this value      | INTEGER       | 150             |
| `resample_tolerance`   | % tolerance for resampling the data to match the input_framerate | DOUBLE        | 0.0             |
| `hmp_model`            | HMP model to use                                                 | STRING        | `PVRED`         |
| `config_file`          | Path to the config file of the HMP model                         | STRING        | `""`            |
| `output_scale_factor`  | Scale factor to apply to the output keypoints                    | DOUBLE        | 1.0             |
| `skeleton_offset`      | [x, y, z] distances between each output skeleton                 | DOUBLE_ARRAY  | [0.0, 0.0, 0.0] |
| `fixed_offset`         | [x, y, z] fixed offset added to each output skeleton             | DOUBLE_ARRAY  | [0.0, 0.0, 0.0] |
| `ignore_output_trans`  | Don't add the model's output trans to the output keypoints       | BOOL          | True            |
| `apply_root_rotation`  | Apply the root rotation to the forward kinematic                 | BOOL          | True            |
| `axis_order`           | Order of the output axis, one of [xyz, yzx, zxy] (right-handed)  | STRING        | `xyz`           |
| `indices_to_publish`   | List of indices of the prediction to publish (-999 for all)*     | INTEGER_ARRAY | [-999]          |
| `save_prediction`      | If set, a prediction will be saved from this frame               | INTEGER       | -1              |
| `save_prediction_path` | Directory where the prediction will be saved                     | STRING        | `""`            |
| `stats_path`           | Directory where the statistics will be saved                     | STRING        | `""`            |

*Only positive indices are considered. [-999] is used to publish all the predictions because empty lists are not allowed as ROS2 parameters.

### xsens_to_smpl
| Parameter                  | Description                                | Type      | Default  |
| -------------------------- | ------------------------------------------ | --------- | -------- |
| `input_joint_angles_topic` | `joint angles topic of XSens MVN suit`     | STRING    | `""`     |
| `input_skeleton_topic`     | `StampedSkeleton topic`                    | STRING    | `""`     |
| `output_topic`             | `output topic for HumanPose messages`      | STRING    | `"pose"` |