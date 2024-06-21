# rt_hmp_utils
This is a ROS2 package to run in real-time the `Human Motion Prediction (HMP)` models.
There are two nodes in this package:
- `pose_publisher`: this node publishes to the `pose_topic` topic the poses read from a dataset like `h36m` or `amass`.
- `pose_processor`: this node subscribes to the `pose_topic` topic and processes the poses to predict the future ones.

The implemented HMP models are:
- `DMGNN` (TODO)
- `HRI` (TODO)
- `PVRED`
- `STT` (TODO)
- `Zero-Velocity`

## Building
go to your workspace:
```bash
cd ~/rt_ws/src
```

build the package:
```bash
colcon build --symlink-install
```

## Running
open two terminals and source the workspace in both:
```bash
source ~/rt_ws/install/setup.bash
```

run the following command in the first terminal:
```bash
ros2 launch rt_hmp_utils pose_processor.launch.py
```

run the following command in the second terminal:
```bash
ros2 launch rt_hmp_utils pose_publisher.launch.py
```