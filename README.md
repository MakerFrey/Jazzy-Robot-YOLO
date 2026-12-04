![Custom-Logo](documents/logo/ROS_YOLO_SIM.png)

<p align="center">
  <img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E" alt="ROS 2 Jazzy">
  <img src="https://img.shields.io/badge/Gazebo-Harmonic-F58113" alt="Gazebo Harmonic">
  <img src="https://img.shields.io/badge/C%2B%2B-17-00599C" alt="C++17">
  <img src="https://img.shields.io/badge/Ubuntu-24.04-E95420" alt="Ubuntu 24.04">
</p>

# Mobile Robot Simulation

Four-wheeled robot simulation built on ROS, Gazebo, and RViz. A PID controller, using AprilTag pose estimates, aligns the robot's heading with the target, enabling autonomous visual target approach. The project pairs AprilTag image centers with YOLO11n object centroids by image timestamp and logs their two-dimensional pixel offsets.

<p align="center">
  <a href="#preview">Preview</a> ·
  <a href="#performance">Performance</a> ·
  <a href="#control-goals">Control Goals</a> ·
  <a href="#challenges">Challenges</a> ·
  <a href="#quick-start">Quick Start</a>
</p>

## Preview

<table>
  <tr>
    <td width="50%" valign="top">
      <strong>1. Simulation & Manual Drive</strong><br>
      <a href="documents/gifs/GIF_Video1.gif"><img src="documents/gifs/GIF_Video1.gif" alt="Wheeled robot moving in Gazebo with the raw camera feed visible in RViz" width="440"></a><br>
     Robot moves based on velocity command inputs. RViz displays the visual camera feed from Gazebo.
    </td>
    <td width="50%" valign="top">
      <strong>2. PID AprilTag Approach</strong><br>
      <a href="documents/gifs/GIF_Video2.gif"><img src="documents/gifs/GIF_Video2.gif" alt="Robot approaching an AprilTag while rqt_plot displays PID errors" width="440"></a><br>
      Tag transform validation. RQT plot is utilzed to display angular, linear errors during steering, forward motion, and combined approach.
    </td>
  </tr>
  <tr>
    <td width="50%" valign="top">
      <strong>3. YOLO11n Detection</strong><br>
      <a href="documents/gifs/GIF_Video3.gif"><img src="documents/gifs/GIF_Video3.gif" alt="RViz displaying YOLO bounding boxes and centroids on the robot camera image" width="440"></a><br>
      Switch between the target class labels (blue), showing bounding boxes (blue), pixel centers (red) for objects in simulation environment displayed via RViz.
    </td>
    <td width="50%" valign="top">
      <strong>4. AprilTag & YOLO</strong><br>
      <a href="documents/gifs/GIF_Video4.gif"><img src="documents/gifs/GIF_Video4.gif" alt="AprilTag 4 and fire hydrant centroid comparison with CSV logging" width="440"></a><br>
      Matches the AprilTag 4 and fire hydrant object measurements from Gazebo by image timestamp and records their centroid offset in a CSV file.
    </td>
  </tr>
</table>

## Performance

### Drive Controller Performance

In [Video 1](documents/gifs/GIF_Video1.gif) the robot moved and forward and turned in Gazebo while the raw camera view changed in RViz. A manual-drive bag, taken after the video, verifies the following results.

| Metric | Value |
| --- | --- |
| Configured Controller Rate | **50 Hz (20 ms per update)** |
| Physics Step | **2 ms** |
| Manual Commands | **20 msgs over 1.90 s** |
| Command Rate | **10 Hz** |
| Forward Velocity | **0.15 m/s** |
| Turn Rate | **0.30 rad/s** |

### Camera & Gazebo Bridge Performance

Rviz displayed the live raw camera image from the bridge published to `/camera/image_raw` and calibration information to `/camera/camera_info`.

| Camera | Value |
| --- | --- |
| Resolution | **640 × 480 px** |
| Optical Center (cx, cy) | **(320, 240) px** |
| Focal Length (fx, fy) | **(554.26, 554.26) px** |
| Command Rate | **10 Hz** |
| Distortion Coefficient | **0** |

With YOLO11n running, `ros2 topic hz` measured each stream. The table uses the final reported window for each topic, where rates and arrival intervals are measured at the subscriber node in wall-clock time. During the capture, **8.566 s** of simulation time elaspsed over **9.729 s** of wall-clock time. 

| ROS Topic | Received | Arrival Interval | Interval Standard Deviation | Final Window |
| --- | ---: | ---: | ---: | ---: |
| `/camera/image_raw` | **12.740 Hz** | 47-109 ms | 10.90 ms | 100 |
| `/detections` | **9.896 Hz** | 4-382 ms | 94.12 ms| 100 |
| `/yolo/image_annotated` | **0.866 Hz** | 831-1590 ms | 206.15 ms | 11 |
| `/yolo/target_centroid` | **0.715 Hz** | 948-1971 ms | 350.39 ms | 9 |


### YOLO11n Detection Performance

Ultralytics' YOLO11n detected all four target classes at the described poses below give as (x, y, yaw) in meters, meters, and radians. Each detection corresponds with a confidence score from the model.

| Target | Class ID | Pose | Confidence |
| --- | ---: | --- | ---: |
| Stop Sign | 11 | (0, 0, 0) | **0.93** |
| Person | 0 | (0, 0, 0) | **0.93** |
| Chair | 56 | (-1.05, 3.50, -1.93) | **0.57** |
| Fire Hydrant | 10 | (0, 0, -0.22) | **0.87** |

### AprilTag vs Centroid Performance

`tag4_take01.csv` recorded **3,848 unique timestamps** over an evaluation time period of **256.47 seconds**. The log identified over **3,692 AprilTag** hits and **149 YOLO11n** hits. Both were present at a total of **141 timestamps**, giving a match coverage percentage of **3.66%** of all logged timestamps and **94.63%** of timestamps with a **YOLO11n** hit.

The table will present the metrics across the matched timestamps:

| Metric | Result (px) |
| --- | ---: |
| $\overline{\text{Horizontal Offset}}$ | **-98.10** |
| $\overline{\text{Vertical Offset}}$ | **-83.37** |
| $\overline{\text{Spacing}}$ | **128.76** |
| $\widetilde{\text{Spacing}}$| **114.83** |
| $\text{Spacing}_{p95}$ | **143.49** |

The straight-line separation (Spacing) was **114.47 px** at the initial logged range **2.103 m** and **143.49 px** at final range **1.568 m**. The two range distances account for **138 of 141 matches**, with three sample taken at an intermediate range value. The result from [Video 4](documents/gifs/GIF_Video4.gif) describes the two features' image positions at the sampled points.

## Control Goals

The goal is to achieve an autonomous visual target approach by steering toward a visible AprilTag target and stop at the configured distance set. To derive the heading and dstance errors, `pid_node` uses the tag's transform relative to the model's `base_link`. Stamped velocity commands are published to `/diff_drive_controller/cmd_vel`. 

| Evaluation | Observation |
| --- | --- |
| Steering | With disabled linear gains the heading error decreases as the robot model turns toward the tag. |
| Forward | With start pose facing the tag, and disabled angular gains, the distance error decreases.  |
| Combined | With heading offset start pose and both controllers enabled, the robot model turns toward the tag and approaches until the determined set stand-off distance. |

`rqt_plot` in [Video 2](documents/gifs/GIF_Video2.gif) is used to display the `/pid/angular_error/data` in radians and `/pid/linear_error/data` in meters. The video includes all three evaluation scenerios.

## Challenges

### Assets Validation

<p align="center">
  <a href="documents/problems/problem_0.png">
    <img src="documents/problems/problem_0.png" alt="Early Gazebo run with bad sign." width="960">
  </a>
</p>

In an earlier run, the assets were a little difficult to get right and be shown properly for the `sim_worlds.sdf`, Seen in the above picture, the stop sign asset isn't quite facing the right way and doesn't have the proper look.
The current launch version loads the stop sign from `model://stop_sign` asset and adds the models directory to `GZ_SIM_RESOURCE_PATH` and now works well.

### The Chair

<p align="center">
  <a href="documents/problems/problem_1.png">
    <img src="documents/problems/problem_1.png" alt="The chair is visible but not detected" width="960">
  </a>
</p>

From the first `pose_robot 0 0 2.45` ran for detecting the chair, it would not put a bounding box or give a confidence value for the chair very clearly seen in the raw image feed on RViz. Because of this, the `pose_robot` had to be continously adjusted until there was a pose found that could detect it ( -1.05 3.50 -1.93). Even at that pose, the confidence value is notably lower (**0.57**) than the other Class IDs. So, perhaps the YOLO11n model used for the detection isn't the best at detecting chairs.

## Quick Start

### Requirements
- [Ubuntu 24.04 LTS](https://documentation.ubuntu.com/release-notes/24.04/)
- [ROS 2 Jazzy — Ubuntu Installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
- [Gazebo Harmonic — ROS Installation](https://gazebosim.org/docs/latest/ros_installation/)
- [Ultralytics YOLO11n](https://docs.ultralytics.com/models/yolo11)
- [OpenCV](https://opencv.org/)
- Graphical URDF Viewer (RViz2)
- [PyTorch & LibTorch](https://pytorch.org/get-started/locally/)

Development environment utilized Windows 11 Visual Studio Code and Ubuntu 24.04 through [WSL2](https://learn.microsoft.com/en-us/windows/wsl/install)

### Setup

**Clone with submodules & assets**
  ```bash
  git clone --recurse-submodules [https://github.com/](https://github.com/)<your-username>/Jazzy-Robot-YOLO.git

  cd ~/Jazzy-Robot-YOLO
  source /opt/ros/jazzy/setup.bash
  rosdep install --from-paths jazzy_robot/src --ignore-src --rosdistro jazzy -r -y

  (cd gazebo_apriltag_harmonic && /usr/bin/python3 generate.py)
  ```

**Export YOLO model**
  ```bash
  curl -fL --retry 3 \
    [https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt](https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt) \
    -o jazzy_robot/YOLO/yolo11n.pt

  python3 jazzy_robot/YOLO/export_yolo.py
  ```

**Build & Launch**
  ```bash
  colcon build --base-paths jazzy_robot/src --symlink-install \
    --cmake-args \
    "-DTorch_DIR=$(python3 -c 'import torch; print(torch.utils.cmake_prefix_path + "/Torch")')" \
    -DCMAKE_BUILD_TYPE=Release

  source install/setup.bash
  ros2 launch jazzy_robot sim.launch.py
  ```

## Contributors
- [MakerFrey](https://github.com/MakerFrey)
- [Jack Crawford](https://github.com/jcrawford14200)
