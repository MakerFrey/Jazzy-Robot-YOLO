# Jazzy Robot

ROS 2 Jazzy package for the four-wheeled robot simulation, AprilTag-guided PID approach, and YOLO11n centroid comparison. For a first-time environment setup, submodule initialization, and model export, start with the [Quick Start](../README.md#quick-start).

## Components

| Component | Role |
| --- | --- |
| [`sim.launch.py`](src/launch/sim.launch.py) | Starts Gazebo Harmonic (`sim_world`), RViz2 (`view.rviz`), the ROS–Gazebo camera/clock bridge, `ros2_control`, and the AprilTag detector. |
| [`pid_node.cpp`](src/src/pid_node.cpp) | Tracks the target AprilTag TF transform to regulate heading and distance; publishes stamped `cmd_vel` commands and PID error topics. |
| [`centroid_node.cpp`](src/src/centroid_node.cpp) | Runs YOLO11n inference via LibTorch (`YOLO/yolo11n.torchscript`) and publishes the annotated camera feed and target centroid. |
| [`compare_tag.cpp`](src/src/compare_tag.cpp) | Pairs AprilTag image centers with YOLO11n centroids by image timestamp and writes 2D pixel offsets to CSV. |

## Package Layout

```text
jazzy_robot/
├ src/
│   ├ config/      # Controller, gz_bridge, and Tag YAML config parameters
│   ├ include/     # C++ header
│   ├ launch/      # sim.launch.py
│   ├ models/      # Custom models (Stop Sign)
│   ├ rviz/        # RViz2 layout (view.rviz)
│   ├ src/         # C++ nodes (pid_node, centroid_node, compare_tag)
│   ├ urdf/        # Robot xacro description
│   └ worlds/      # Gazebo (sim_world)
├── YOLO/          # Weights (yolo11n.pt), yolo11n.torchscript, and export_yolo.py
└── logger/        # rRosbags, topic rate logs, and logger CSV files
```

## Build & Verification

```bash
source /opt/ros/jazzy/setup.bash

colcon build --base-paths jazzy_robot/src --symlink-install \
  --cmake-args \
  "-DTorch_DIR=$(python3 -c 'import torch; print(torch.utils.cmake_prefix_path + "/Torch")')" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

After building, source overlay and verify packages.

```bash
source install/setup.bash
ros2 pkg executables jazzy_robot
```

Expected Output:

```text
jazzy_robot centroid_node
jazzy_robot compare_tag
jazzy_robot pid_node
```

## Run the Simulation

Start the simulation stack in **Terminal A** from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch jazzy_robot sim.launch.py
```

## Demo Command Guides & Results

- [Video 1 command guide](../documents/videos/Video%201.txt) — Manual drive & raw camera
- [Video 2 command guide](../documents/videos/Video%202.txt) — AprilTag tracking & PID evaluations
- [Video 3 command guide](../documents/videos/Video%203.txt) — YOLO11n detections & object centroids
- [Video 4 command guide](../documents/videos/Video%204.txt) — AprilTag & YOLO centroid comparison
- [Quick Start](../README.md#quick-start) 