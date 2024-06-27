# rt_hmp_utils
This is a ROS2 package to run in real-time the `Human Motion Prediction (HMP)` models.
There are two nodes in this package:
- `pose_publisher`: this node publishes to the `pose_topic` topic the poses read from a dataset like `h36m` or `amass`.
- `pose_processor`: this node subscribes to the `pose_topic` topic and processes the poses to predict the future ones.

### Implemented HMP models
- [DMGNN](https://github.com/Human-Pose-Forecasting/DMGNN) (TODO)
- [HRI](https://github.com/Human-Pose-Forecasting/HisRepItself) (h36m only)
- [PVRED](https://github.com/Human-Pose-Forecasting/PVRED)
- [STT](https://github.com/Human-Pose-Forecasting/spatio-temporal-transformer) (TODO)
- Zero-Velocity

### Contents
- [Dependencies](#dependencies)
- [Getting started](#getting-started)
- [Running](#running)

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

### 1. Open two terminals and source the workspace in both:
```bash
source ~/rt_ws/install/setup.bash
```

### 2. Run the following command in the first terminal:
```bash
ros2 launch rt_hmp_utils pose_processor.launch.py
```

### 3. Run the following command in the second terminal:
```bash
ros2 launch rt_hmp_utils pose_publisher.launch.py
```