# Autonomous AI-Powered DEEP Robotics Lynx M20 in a Construction-Site Environment

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-blue?logo=ros)
![Gazebo Fortress](https://img.shields.io/badge/Gazebo-Fortress-orange)
![Nav2](https://img.shields.io/badge/Navigation-Nav2_%2B_SLAM_Toolbox-green)
![YOLOv8](https://img.shields.io/badge/AI-Ultralytics_YOLOv8-purple)
![PyTorch](https://img.shields.io/badge/PyTorch-Deep_Learning-EE4C2C?logo=pytorch)
![OpenCV](https://img.shields.io/badge/OpenCV-Computer_Vision-5C3EE8?logo=opencv)
![Python 3](https://img.shields.io/badge/Python-3.10-3776AB?logo=python)
![License](https://img.shields.io/badge/License-Apache_2.0-lightgrey)

An end-to-end autonomous mobile robot (AMR) simulation featuring a custom **DEEP Robotics Lynx M20** 4-wheel robot operating in a realistic **construction-site environment** using **ROS 2 Humble**, **Ignition Gazebo Fortress**, **SLAM Toolbox**, **Nav2**, **Ultralytics YOLOv8**, and **LiDAR–Camera Sensor Fusion**.

---

## Demo Video

Watch the autonomous simulation demo: [media/demo_construction_nav2.mp4](media/demo_construction_nav2.mp4)

---

## Key Features

- **Custom Lynx M20 URDF/Xacro Model**: 4-wheel skid-steer kinematics (`wheel_separation = 0.40 m`, `wheel_radius = 0.09 m`) with anisotropic wheel friction, 360° GPU LiDAR, and front RGB camera (`camera_optical_frame`).
- **Construction-Site Simulation**: Multi-zone construction environment featuring walls, dirt piles, cement bags, sawhorses, 3 climbable multi-step platforms, workers, construction vehicles, cones, and barrels.
- **Online SLAM & Nav2 Autonomous Navigation**: Real-time 2D occupancy grid mapping (`slam_toolbox`), A* global path planning (`NavfnPlanner`), local trajectory tracking (`DWBLocalPlanner`), obstacle avoidance, and automatic recovery behaviors via RViz2 **Nav2 Goal**.
- **YOLOv8 Real-Time Object Detection**: Python ROS 2 node subscribing to `/m20/camera/image_raw`, performing YOLOv8 inference (`yolov8n.pt`), and publishing `/m20/yolo/detections` (`vision_msgs/Detection2DArray`) and `/m20/yolo/image_annotated` with green bounding boxes, class labels, confidence scores, and live CPU/GPU usage %.
- **LiDAR–YOLO Sensor Fusion**: Synchronizes `/scan` and `/m20/yolo/detections` via `message_filters` (`ApproximateTimeSynchronizer`), projects 3D LiDAR points into `camera_optical_frame` using `TF2` and `CameraInfo` intrinsics, computes physical object distances in meters, and publishes `/m20/fusion/obstacles` (`PointCloud2`) directly into Nav2's local and global costmaps along with `/m20/fusion/markers` (`MarkerArray`) in RViz2.

---

## System Architecture

```text
+-----------------------------------------------------------------------+
|                    3D CONSTRUCTION-SITE SIMULATION                    |
|     Ignition Gazebo Fortress: Construction World + 3 Step Areas       |
|                 Robot: Custom DEEP Robotics Lynx M20                  |
+----------------------------------+------------------------------------+
                                   |
          +------------------------+------------------------+
          | (/scan, /odom, /clock)                          | (/m20/camera/image_raw)
          v                                                 v
+------------------------+                       +------------------------------+
|  SLAM & ODOMETRY       |                       |   AI VISION (YOLOv8)         |
|  slam_toolbox + TF2    |                       | Detects workers, vehicles &  |
|  Builds /map & tracks  |                       | props with green boxes+names |
|  robot pose            |                       +--------------+---------------+
+-----------+------------+                                      |
            |                                                   | (Detection2DArray)
            |              +------------------------------------+
            |              v
            |   +-----------------------------------------------+
            |   |       LiDAR + CAMERA SENSOR FUSION            |
            |   |  message_filters + TF2 + CameraInfo math      |
            |   |  Computes physical distance -> PointCloud2    |
            |   +----------------------+------------------------+
            |                          |
            +------------+-------------+
                         v
+-----------------------------------------------------------------------+
|                AUTONOMOUS NAVIGATION (ROS 2 Nav2)                     |
|  Updates global/local costmaps, plans A* path, drives M20 via         |
|  /cmd_vel, stops/replans around obstacles, reaches RViz2 Nav2 Goal.   |
+-----------------------------------------------------------------------+
```

---

## Technology Stack

| Layer | Technologies |
|---|---|
| **OS & Middleware** | Ubuntu 22.04 LTS, ROS 2 Humble (`rclpy`, `rclcpp`) |
| **Simulation** | Ignition Gazebo Fortress (`ogre2`), `ros_gz_sim`, `ros_gz_bridge`, URDF/Xacro, SDF |
| **SLAM & Navigation** | `slam_toolbox`, ROS 2 Nav2 (`NavfnPlanner`, `DWBLocalPlanner`, `Costmap2D`), RViz2 |
| **AI & Computer Vision** | Python 3, PyTorch, Ultralytics YOLOv8, OpenCV, NumPy, `cv_bridge` |
| **Sensor Fusion** | `message_filters`, `tf2_ros`, `vision_msgs`, `sensor_msgs`, `visualization_msgs` |

---

## Repository Structure

```text
lynx-m20-autonomous-construction-nav2/
├── media/
│   └── demo_construction_nav2.mp4        # Simulation demonstration video
├── src/
│   └── m20_construction_sim/
│       ├── config/
│       │   ├── m20_ai_nav2.rviz          # Custom RViz2 layout (Map, Costmaps, Markers, YOLO Camera)
│       │   ├── nav2_params.yaml          # Nav2 planner, controller & fused costmap parameters
│       │   └── slam_params.yaml          # Online async SLAM Toolbox configuration
│       ├── launch/
│       │   ├── construction_world.launch.py
│       │   ├── m20_construction.launch.py
│       │   ├── m20_nav2_slam.launch.py
│       │   ├── m20_yolo.launch.py
│       │   └── m20_autonomous_ai.launch.py  # Unified full-system launch
│       ├── meshes/                       # Construction-site 3D meshes & textures
│       ├── scripts/
│       │   ├── odom_to_tf.py             # Odometry to TF2 broadcaster
│       │   ├── yolo_detector_node.py     # YOLOv8 object detector + CPU/GPU % monitor
│       │   └── lidar_yolo_fusion_node.py # Synchronized LiDAR-YOLO 3D sensor fusion
│       ├── urdf/
│       │   └── m20_construction.urdf.xacro
│       ├── worlds/
│       │   └── construction.sdf
│       ├── CMakeLists.txt
│       └── package.xml
├── .gitignore
├── requirements.txt
└── README.md
```

---

## Prerequisites & Installation

1. **System & ROS 2 Humble Packages**:
   ```bash
   sudo apt-get update
   sudo apt-get install -y \
     ros-humble-ros-gz \
     ros-humble-nav2-bringup \
     ros-humble-slam-toolbox \
     ros-humble-vision-msgs \
     ros-humble-cv-bridge \
     ros-humble-xacro \
     ros-humble-robot-state-publisher
   ```

2. **Python Dependencies**:
   ```bash
   pip install -r requirements.txt
   ```

---

## Build & Run

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch m20_construction_sim m20_autonomous_ai.launch.py
```

### Sending Autonomous Goals in RViz2
1. Wait for Gazebo and RViz2 to initialize (`Navigation: active` in the bottom-left panel).
2. Click **Nav2 Goal** in the top RViz2 toolbar.
3. Click and drag on any open white/grey area of the map to set the target position and orientation.
4. View the live YOLOv8 detections and CPU/GPU utilization under **Displays → `AI_Perception` → `YOLOCamera`**.

---

## Key ROS 2 Topics

| Topic | Message Type | Description |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | 360° LiDAR measurements |
| `/m20/camera/image_raw` | `sensor_msgs/Image` | Front RGB camera feed |
| `/m20/camera/camera_info` | `sensor_msgs/CameraInfo` | Camera intrinsics for 3D-2D projection |
| `/m20/yolo/detections` | `vision_msgs/Detection2DArray` | Detected classes, bounding boxes & scores |
| `/m20/yolo/image_annotated` | `sensor_msgs/Image` | Annotated camera feed with green boxes & CPU/GPU % |
| `/m20/fusion/obstacles` | `sensor_msgs/PointCloud2` | Fused 3D obstacle points for Nav2 costmaps |
| `/m20/fusion/markers` | `visualization_msgs/MarkerArray` | 3D obstacle spheres & distance labels in RViz2 |
| `/odom` | `nav_msgs/Odometry` | Wheel odometry |
| `/cmd_vel` | `geometry_msgs/Twist` | Autonomous velocity commands |
| `/map` | `nav_msgs/OccupancyGrid` | Live SLAM occupancy map |
