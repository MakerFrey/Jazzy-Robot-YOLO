# Third-Party Notices

The robot simulation uses upstream robot design references, AprilTag assets, Gazebo Fuel models, and pretrained YOLO11n weights. The links below identify the source of each component.

| Component | Use in this project | Source |
| --- | --- | --- |
| Wheeled robot design | Visual design and dimensions basis for the robot Xacro | [MakerFrey](https://github.com/MakerFrey) |
| Gazebo AprilTag generator | Generates Harmonic-compatible AprilTag models used by `sim_world` | [Rick Armstrong’s Harmonic branch](https://github.com/rickarmstrong/gazebo_apriltag/tree/harmonic), based on [Koide’s original generator](https://github.com/koide3/gazebo_apriltag) |
| AprilTag images | Supplies the `tag36h11` textures used by the generator | [AprilRobotics `apriltag-imgs`](https://github.com/AprilRobotics/apriltag-imgs) |
| Fire hydrant, version 3 | Object detection target in the Gazebo | [Open Robotics on Gazebo Fuel](https://fuel.gazebosim.org/1.0/OpenRobotics/models/Fire%20hydrant/3) |
| Standing person | Object detection target in the Gazebo | [Open Robotics on Gazebo Fuel](https://fuel.gazebosim.org/1.0/OpenRobotics/models/Standing%20person) |
| Office chair | Object detection target in the Gazebo | [Open Robotics on Gazebo Fuel](https://fuel.gazebosim.org/1.0/OpenRobotics/models/Office%20Chair) |
| YOLO11n | Pretrained detector exported to TorchScript for CPU inference with LibTorch | [Ultralytics YOLO11](https://docs.ultralytics.com/models/yolo11/) and [upstream model weights](https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n.pt) |

The references are located in the [robot Xacro](../../jazzy_robot/src/urdf/jazzy_wheeled_robot.urdf.xacro), the [Gazebo world](../../jazzy_robot/src/worlds/world.sdf), and the [submodule configuration](../../.gitmodules). See the [repository license](../../LICENSE) for the project and the upstream sources above for their respective license notices.