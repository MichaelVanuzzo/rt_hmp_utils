# rt_hmp_utils

This is a ROS2 package designed to run the `Human Motion Prediction (HMP)` models in real-time. The package includes three main nodes:

- **`pose_publisher`**: Publishes poses read from a dataset (`h36m` or `amass`) as a `HumanPose` message.
- **`pose_processor`**: Subscribes to `HumanPose` messages, processes the poses, and predicts future ones. The predictions are published as a `SkeletonGroup` message and as a `HumanPoseSeq` message for visualization in Unity.
- **`xsens_to_smpl`**: Converts Xsens output to a `HumanPose` message with the SMPL body type.

---

## Implemented HMP Models

The following HMP models are implemented in this package:

- [DMGNN](https://github.com/Human-Pose-Forecasting/DMGNN/tree/master_rt)
- [HRI](https://github.com/Human-Pose-Forecasting/HisRepItself/tree/master_rt)
- [PVRED](https://github.com/Human-Pose-Forecasting/PVRED/tree/master_rt)
- Zero-Velocity

---

## Dependencies

### 1. Install `hmp_utils`

Follow the [installation instructions](https://github.com/Human-Pose-Forecasting/hmp_utils).

### 2. Required Repositories

The following repositories are required for this package:

- [rt_hmp_interfaces](https://github.com/Human-Pose-Forecasting/rt_hmp_interfaces.git)
- [skeleton_msgs](https://github.com/HiROS-unipd/skeleton_msgs.git)
- [skeleton_publisher](https://github.com/mguidolin/skeleton_publisher.git)
- [skeleton_visualizer](https://github.com/mguidolin/skeleton_visualizer.git)
- [xsens_mvn_driver](https://github.com/WEM-Platform/xsens_mvn_driver.git)
- [mvn_converter](https://github.com/mguidolin/mvn_converter.git)

Alternatively, you can directly download the following repositories, which include all dependencies:

- [pose-estimation](https://github.com/Human-Motion-Prediction/pose-estimation.git)
- [pose-estimation-launch](https://github.com/Human-Motion-Prediction/pose-estimation-launch.git)

Refer to the [README](https://github.com/Human-Motion-Prediction/pose-estimation/blob/main/README.md) of the `pose-estimation` repository for detailed dependency instructions.

### 3. Install the Xsens SDK

To use the Xsens related noded, install the Xsens SDK:

- Visit the [Xsens support page](https://www.movella.com/support/software-documentation) and download the MTw Awinda Software Suite for your operating system.
- Fill out the required form (you can use random information) and submit it to access the download section.
- Download the file and extract it.
- Make the installation script executable:

    ```bash
    chmod +x mtsdk_linux-******.sh
    ```

- Run the script as sudo:

    ```bash
    sudo ./mtsdk_linux-******.sh
    ```

### 4. Install `tf-transformations`

Install the `tf-transformations` package, which is a dependency for this project. You can install it using the following command:

```bash
sudo apt-get install ros-${ROS_DISTRO}-tf-transformations
```

Alternatively, you can use `rosdep` to install all dependencies, including `tf-transformations`:

```bash
rosdep install --from-paths src --ignore-src -r -y
```

Ensure that all dependencies are correctly installed before proceeding.

## Running the Package

Set the appropriate parameters in the launch files (config files, model name, framerate, etc.) and follow these steps:

### 1. Source the Workspace

Open a terminal and source the workspace:

```bash
source ~/rt_ws/install/setup.bash
```

### 2. Launch the Package

Run the following command:

```bash
ros2 launch rt_hmp_utils <launch_file>.launch.py
```

### Examples

- **Run the `dmgnn` model with the `amass` dataset**:

  ```bash
  ros2 launch rt_hmp_utils master_amass_dmgnn.launch.py
  ```

- **Run the `pvred` model with the `h36m` dataset**:

  ```bash
  ros2 launch rt_hmp_utils master_h36m_pvred.launch.py
  ```

- **Run the `zero-velocity` model with the `xsens` system**:

  ```bash
  ros2 launch rt_hmp_utils master_xsens_zero.launch.py
  ```

---

## Parameter Examples

### Example 1: Show All Predictions

Display all predictions side by side without movement or root rotation:

```py
{"skeleton_offset": [0.3, 0.0, 0.0]},
{"fixed_offset": [0.0, 0.0, 1.0]},
{"ignore_output_trans": True},
{"apply_root_rotation": False},
{"axis_order": "xyz"},
{"indices_to_publish": [-999]},
```

### Example 2: Show the Tenth Prediction

Display only the tenth prediction, allowing movement and root rotation:

```py
{"skeleton_offset": [0.0, 0.0, 0.0]},
{"fixed_offset": [0.0, 0.0, 0.0]},
{"ignore_output_trans": False},
{"apply_root_rotation": True},
{"axis_order": "xyz"},
{"indices_to_publish": [10]},
```

---

## Visualizing Predictions

To visualize predictions, configure the `skeleton_group_visualizer` launch file appropriately.

### Steps

1. Open a new terminal and run RViz:

   ```bash
   rviz2
   ```

2. In RViz:
   - Set the `Fixed Frame`.
   - Add the `MarkerArray` display and set the `Topic` to the `output_topic` specified in the `skeleton_group_visualizer` launch file.

---

## Adding a New HMP Model

To integrate a new HMP model, follow these steps:

1. Add the submodule to the `rt_hmp_utils/hmp_models` folder.
2. Create a processor class in the submodule that inherits from `BaseProcessor` (located in `rt_hmp_utils/model_processors/base_processor.py`).
3. Import the new processor in `rt_hmp_utils/hmp_models_enum.py` and add the corresponding enum value.
4. Create a new launch file in the `launch` folder.
5. Update the [Implemented HMP Models](#implemented-hmp-models) section of this README with the new model.

---

## Node Parameters

### `pose_publisher`

| Parameter      | Description                            | Type    | Default       |
| -------------- | -------------------------------------- | ------- | ------------- |
| `output_topic` | Output topic for HumanPose messages    | STRING  | `pose`        |
| `framerate`    | FPS for pose publishing                | INTEGER | 25            |
| `resample`     | Resample mocap data to match framerate | BOOL    | False         |
| `dataset`      | Dataset to read the poses from         | STRING  | `h36m`        |
| `dataset_path` | Absolute path of the dataset folder    | STRING  | `~/datasets/` |

### `pose_processor`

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

*Only positive indices are considered. Use `[-999]` to publish all predictions (empty lists are not allowed as ROS2 parameters).

### `xsens_to_smpl`

| Parameter                  | Description                                | Type      | Default  |
| -------------------------- | ------------------------------------------ | --------- | -------- |
| `input_joint_angles_topic` | Joint angles topic of XSens MVN suit       | STRING    | `""`     |
| `input_skeleton_topic`     | StampedSkeleton topic with translation     | STRING    | `""`     |
| `output_topic`             | Output topic for HumanPose messages        | STRING    | `"pose"` |
