# ORB-SLAM2 + robot_localization — Drone Pose Estimation

![ROS](https://img.shields.io/badge/ROS-Kinetic-22314E?style=flat&logo=ros&logoColor=white)
![Ubuntu](https://img.shields.io/badge/Ubuntu-16.04-E95420?style=flat&logo=ubuntu&logoColor=white)
![Python](https://img.shields.io/badge/Python-2.7-3776AB?style=flat&logo=python&logoColor=white)
![C++](https://img.shields.io/badge/C%2B%2B-11-00599C?style=flat&logo=c%2B%2B&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-SLAM-5C3EE8?style=flat&logo=opencv&logoColor=white)
![License](https://img.shields.io/badge/License-GPL--3.0-blue?style=flat)

**Robotics — Final Project | Universidad Anáhuac Mayab**

Sensor fusion system that combines monocular visual odometry from **ORB-SLAM 2** with IMU odometry from a **Parrot Bebop 2** drone using an Extended Kalman Filter (EKF) via the `robot_localization` ROS package.

> Based on: Moore, T. & Stouch, D. (2016). *A Generalized Extended Kalman Filter Implementation for the Robot Operating System*. IIAS-13. [PDF](http://docs.ros.org/en/melodic/api/robot_localization/html/_downloads/robot_localization_ias13_revised.pdf)

---

## Overview

```
┌──────────────────────┐     PoseWithCovarianceStamped     ┌─────────────────────────┐
│   ORB-SLAM 2 Mono    │ ──────────────────────────────►   │                         │
│  (monocular camera)  │   /processed_pose                 │   robot_localization    │
└──────────────────────┘                                   │       EKF node          │──► /odometry/filtered
                                                           │                         │
┌──────────────────────┐     Odometry                      │                         │
│   Bebop 2 IMU        │ ──────────────────────────────►   │                         │
│   /bebop/odom        │                                   └─────────────────────────┘
└──────────────────────┘
```

The ORB-SLAM 2 pose (which lacks covariance) is augmented with a covariance matrix via `covariance_matrix_pose.py` before being fed into the EKF. The filter outputs a smooth, fused pose estimate on `/odometry/filtered`.

---

## Prerequisites

| Dependency | Purpose | Link |
|---|---|---|
| ROS Kinetic | Middleware | [ros.org](http://wiki.ros.org/kinetic) |
| Bebop Autonomy | Drone driver & IMU | [docs](https://bebop-autonomy.readthedocs.io/en/latest/) |
| orb_slam_2_ros | ORB-SLAM 2 ROS node | [GitHub](https://github.com/appliedAI-Initiative/orb_slam_2_ros) |
| robot_localization | EKF sensor fusion | `apt` package |
| tf *(optional)* | Frame visualization | `apt` package |

Camera calibration for ORB-SLAM 2 is required — follow the [OpenCV calibration guide](https://docs.opencv.org/2.4/doc/tutorials/calib3d/camera_calibration/camera_calibration.html).

---

## Installation

**1. Install ROS dependencies**
```bash
sudo apt-get install ros-kinetic-robot-localization
sudo apt install ros-kinetic-tf          # optional
```

**2. Clone and build**
```bash
git clone https://github.com/SebMay99/ORB-SLAM2_robot_localization
cd ORB-SLAM2_robot_localization/catkin_ws/
catkin_make
```

---

## Usage

### 1. Launch the Bebop 2 driver

Connect to the drone's Wi-Fi, then:

```bash
roslaunch bebop_driver bebop_node.launch
```

Verify IMU odometry is publishing:

```bash
rostopic echo /bebop/odom
```

### 2. Run ORB-SLAM 2

```bash
# Launch ORB-SLAM 2 monocular node
roslaunch orb_slam2_ros [your_launch_file].launch

# Visualize debug image
rosrun image_view image_view image:=/orb_slam2_mono/debug_image
```

> Update `~/orb_slam_2_ros/orb_slam2/config/[your_calibration_file].yaml` with your camera calibration.

### 3. Add covariance to the SLAM pose

ORB-SLAM 2 does not publish pose covariance. This script wraps the pose and adds a covariance matrix, publishing on `/processed_pose`:

```bash
python covariance_matrix_pose.py
```

### 4. Run the EKF

EKF parameters can be tuned in `catkin_ws/src/summit_odometry/config/ekf_localization.yaml`.

```bash
cd catkin_ws/ && source devel/setup.bash
roslaunch summit_odometry start_filter.launch
```

Read the filtered pose output:

```bash
rostopic echo odometry/filtered
```

### 5. TF tree *(optional)*

```bash
# Visualize the full TF tree
rosrun tf view_frames

# Publish static map → odom transform (same origin for Bebop 2)
rosrun tf static_transform_publisher 0 0 0 0 0 0 map odom 100
```

---

## Repository Structure

```
ORB-SLAM2_robot_localization/
├── catkin_ws/
│   └── src/
│       └── summit_odometry/
│           ├── config/
│           │   └── ekf_localization.yaml   # EKF tuning parameters
│           └── launch/
│               └── start_filter.launch     # EKF launch file
├── covariance_matrix_pose.py               # Adds covariance to ORB-SLAM 2 pose
├── LICENSE
└── README.md
```

---

## Reference

Moore, T. & Stouch, D. (2016). *A Generalized Extended Kalman Filter Implementation for the Robot Operating System*. Intelligent Autonomous Systems 13, pp. 335–348. DOI: [10.1007/978-3-319-08338-4_25](https://doi.org/10.1007/978-3-319-08338-4_25)
