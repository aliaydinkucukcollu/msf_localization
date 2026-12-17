# Multi Sensor Fusion (MSF) Localization

**Multi Sensor Fusion Localization using Kalman Filters**

A modular C++/ROS 2 localization framework for estimating robot/vehicle state by combining measurements from multiple sensors using Kalman-filter-based state estimation.

The project is designed with a separation between the **localization/estimation core** and the **ROS 2 interface**, making the estimation algorithms reusable outside of ROS 2.

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-22314E.svg)](https://docs.ros.org/en/humble/)
[![Ubuntu](https://img.shields.io/badge/Ubuntu-22.04-E95420.svg)](https://ubuntu.com/)
[![C++](https://img.shields.io/badge/C%2B%2B-17-blue.svg)](https://en.cppreference.com/)
[![Docker](https://img.shields.io/badge/Docker-supported-2496ED.svg)](docker/Dockerfile)
[![License](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

---

## Table of Contents

- [Overview](#overview)
- [Architecture](#architecture)
- [ROS 2 Interface](#ros-2-interface)
- [Installation](#installation)
- [Usage](#usage)
- [Testing](#testing)
- [Datasets](#datasets)
- [Design Goals](#design-goals)

---

## Overview

Modern autonomous vehicles and mobile robots typically rely on several complementary sensors for localization.

For example:

- **IMU** provides high-rate motion information but accumulates drift.
- **GNSS** provides globally referenced position but may be noisy or temporarily unavailable.

Multi-sensor fusion combines these measurements into a single state estimate that is generally more robust than relying on an individual sensor.

This project provides a framework for implementing and experimenting with such localization algorithms using **Kalman filtering**.

---

## Architecture

The project is divided into two main components:

```text
├── data                  // dataset bags (mounted into Docker at /data)
├── docker                // Dockerfile, docker-compose.yml, entrypoint
├── docs
│   └── images
├── LICENSE
├── msf_localization_core // Core Library
│   ├── CMakeLists.txt
│   ├── docs              // math foundation
│   ├── examples          // lkf_demo, ekf_demo, ukf_demo, eskf_demo
│   ├── include
│   └── src
├── msf_localization_ros2 // ROS2 API
│   ├── CMakeLists.txt
│   ├── config            // one parameter file per dataset
│   ├── include
│   ├── launch            // one launch file per dataset
│   ├── output            // saved trajectories
│   ├── package.xml
│   ├── rviz
│   └── src
└── README.md
```

The repository currently contains a dedicated `msf_localization_core` package for the estimation algorithms and an `msf_localization_ros2` package containing the ROS 2 integration, launch files, configuration and RViz resources. 

### `msf_localization_core`

The core library contains the localization and filtering logic.

Its purpose is to remain independent from ROS-specific message types and communication mechanisms wherever possible.

This makes it possible to use the estimation algorithms in:

- ROS 2 nodes
- standalone C++ applications
- simulation environments
- offline dataset processing
- unit tests and research experiments

Currently core library supports four types of filter as:

- [`Linear Kalman Filter (LKF)`](msf_localization_core/docs/lkf_math.md)
- [`Extended Kalman Filter (EKF)`](msf_localization_core/docs/ekf_math.md)
- [`Unscented Kalman Filter (UKF)`](msf_localization_core/docs/ukf_math.md)
- [`Error-State Kalman Filter (ESKF)`](msf_localization_core/docs/eskf_math.md)

### `msf_localization_ros2`

The ROS 2 package provides the interface between the estimation core and the ROS ecosystem.

It contains:

- ROS 2 node implementation
- configuration files
- launch files
- RViz configuration
- ROS 2 publishers/subscribers

---

## ROS 2 Interface

The node `msf_localization_ros2_node` estimates the 9-DoF state `[x, y, z, roll, pitch, yaw, vx, vy, vz]`. The IMU drives the prediction step and the GNSS fixes drive the update step. Topic names are set in the parameter files in `msf_localization_ros2/config/`; the defaults below are from `params.yaml`.

### Input Topics

| Parameter | Default Topic | Message Type | Description |
|---|---|---|---|
| `imu_topic` | `/kitti/oxts/imu` | `sensor_msgs/msg/Imu` | Linear acceleration [m/s²] (gravity included, z-up frame) and angular velocity [rad/s]. `header.stamp` is used to compute the prediction time step. |
| `gnss_topic` | `/kitti/oxts/gps/fix` | `sensor_msgs/msg/NavSatFix` | WGS84 latitude, longitude and altitude. The first valid fix sets the map origin. Fixes with `STATUS_NO_FIX` or NaN values are rejected. `position_covariance` is used as the measurement covariance when its type is not `UNKNOWN`. |

### Output Topics

| Parameter | Default Topic | Message Type | Rate | Description |
|---|---|---|---|---|
| `odometry_topic` | `/filter/odometry` | `nav_msgs/msg/Odometry` | 10 Hz | Estimated pose of `base_link` in `map` with covariance, and estimated linear velocity. |
| `trajectory_topic` | `/filter/trajectory` | `nav_msgs/msg/Path` | 10 Hz | Estimated trajectory in `map` (last 10000 poses). |
| `fused_gnss_topic` | `/filter/fix` | `sensor_msgs/msg/NavSatFix` | 10 Hz | Estimated position as WGS84 latitude, longitude and altitude, with ENU position covariance. |
| – | `/tf` | `tf2_msgs/msg/TFMessage` | 10 Hz | `map` → `base_link` transform. |
| – | `/tf_static` | `tf2_msgs/msg/TFMessage` | once | `earth` (ECEF) → `map` (ENU) transform, published when the origin is set. |

Frame names are set with the `world_frame` (`earth`), `map_frame` (`map`) and `body_frame` (`base_link`) parameters, following [REP-105](https://www.ros.org/reps/rep-0105.html).

### Output Files

| Parameter | Location | Format | Description |
|---|---|---|---|
| `save_trajectory` | `msf_localization_ros2/output/<filter_type>_trajectory_<YYYYmmdd_HHMMSS>.txt` | [TUM](https://github.com/MichaelGrupp/evo/wiki/Formats#tum---tum-rgb-d-dataset-trajectory-format) text: `timestamp x y z qx qy qz qw` | Estimated poses of `base_link` in `map`, stamped with the sensor time. The folder can be changed with `trajectory_output_dir`. |

Saved trajectories can be evaluated with [evo](https://github.com/MichaelGrupp/evo) (already installed in the Docker image):

```bash
# plot a trajectory
evo_traj tum msf_localization_ros2/output/<file>.txt --plot

# absolute pose error against a ground truth trajectory in TUM format
evo_ape tum <ground_truth>.txt msf_localization_ros2/output/<file>.txt --align --plot
```

---

## Installation

Two options are available: a native installation on Ubuntu 22.04 with ROS 2 Humble, or a Docker image that already contains all dependencies.

### Option 1: Native Installation (without Docker)

**Requirements**

- Ubuntu 22.04
- [ROS 2 Humble](https://docs.ros.org/en/humble/Installation.html)
- Eigen3
- GeographicLib

**1. Create a workspace and clone the repository**

```bash
mkdir -p ~/msf_ws/src && cd ~/msf_ws/src
git clone -b humble-dev https://github.com/aliaydinkucukcollu/msf_localization.git
cd ~/msf_ws
```

**2. Install the dependencies**

```bash
source /opt/ros/humble/setup.bash

# Eigen3 and GeographicLib
sudo apt install libeigen3-dev libgeographic-dev geographiclib-tools

# GoogleTest (optional, only for the unit tests)
sudo apt install libgtest-dev

# remaining ROS 2 dependencies from package.xml
rosdep install --from-paths src --ignore-src -y
```

> On Ubuntu 24.04 (ROS 2 Jazzy) the GeographicLib package is named `libgeographiclib-dev`.

**3. Build the workspace**

```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

**4. Source the workspace**

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

### Option 2: Docker

The image is based on ROS 2 Humble and contains all project dependencies (Eigen3, GeographicLib, rclcpp, tf2, RViz2, rosbag2 with MCAP, CycloneDDS, the [`rosbags`](https://gitlab.com/ternaris/rosbags) converter and the [evo](https://github.com/MichaelGrupp/evo) trajectory evaluation tools). The workspace is built inside the image at `/ros2_ws`.

**Requirements**

- [Docker Engine](https://docs.docker.com/engine/install/) with the Compose plugin

**1. Clone the repository**

```bash
git clone -b humble-dev https://github.com/aliaydinkucukcollu/msf_localization.git
cd msf_localization
```

**2. Build the image**

Pass your user IDs so files written by the container (e.g. saved trajectories) are owned by you:

```bash
USER_UID=$(id -u) USER_GID=$(id -g) docker compose -f docker/docker-compose.yml build
```

**3. Run the container**

Allow the container to open RViz on your display, then start a launch file:

```bash
xhost +local:

DATA_DIR=/path/to/datasets docker compose -f docker/docker-compose.yml run --rm msf_localization \
  ros2 launch msf_localization_ros2 kitti_raw.launch.py
```

Start an interactive shell in a second container, e.g. to play a bag:

```bash
DATA_DIR=/path/to/datasets docker compose -f docker/docker-compose.yml run --rm msf_localization bash
```

Notes:

- `DATA_DIR` is mounted at `/data` (default: `<repo>/data`).
- `msf_localization_ros2/output` is mounted into the container, so saved trajectories appear on the host.
- The container uses the host network; `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION` are taken from your shell.

---

## Usage

### Launch Files

Each dataset has its own launch file and parameter file. All launch files start the localization node and RViz.

| Launch File | Parameter File | Dataset |
|---|---|---|
| `msf_localization_ros2.launch.py` | `params.yaml` | Default (KITTI Raw topics) |
| `kitti_raw.launch.py` | `kitti_raw.yaml` | [KITTI Raw](#kitti-raw) |
| `fusion_portable_v2.launch.py` | `fusion_portable_v2.yaml` | [FusionPortableV2](#fusionportablev2) |
| `urban_nav.launch.py` | `urban_nav.yaml` | [UrbanNav](#urbannav) |
| `boreas.launch.py` | `boreas.yaml` | [Boreas](#boreas) |

Run a launch file, then play a ROS 2 bag in a second terminal:

```bash
ros2 launch msf_localization_ros2 kitti_raw.launch.py

ros2 bag play /path/to/<bag_folder>
```

The filter can be selected at launch time, overriding `filter_type` in the parameter file:

```bash
ros2 launch msf_localization_ros2 kitti_raw.launch.py filter_type:=UKF
```

A custom parameter file can be passed to the default launch file:

```bash
ros2 launch msf_localization_ros2 msf_localization_ros2.launch.py config_file:=/path/to/params.yaml
```

### Main Parameters

| Parameter | Type | Description |
|---|---|---|
| `filter_type` | string | `LKF`, `EKF`, `UKF` or `ESKF` |
| `use_datum` | bool | Use `datum` as the map origin instead of the first GNSS fix |
| `datum` | double[3] | Map origin `[latitude, longitude, altitude]` |
| `save_trajectory` | bool | Save the estimated trajectory to a file |
| `trajectory_output_dir` | string | Output folder for saved trajectories (empty: `msf_localization_ros2/output`) |

### Converting ROS 1 Bags

KITTI Raw (kitti2bag), FusionPortableV2 and UrbanNav are distributed as ROS 1 bags. Convert them to ROS 2 with [`rosbags`](https://gitlab.com/ternaris/rosbags) (already installed in the Docker image):

```bash
pip install rosbags
rosbags-convert --src <sequence>.bag --dst <sequence_ros2>
```

### Core Library Examples

The core library can be used without ROS 2. Four examples simulate a vehicle with 100 Hz IMU and 1 Hz GNSS input (`ekf_demo`, `ukf_demo` and `eskf_demo` use the same scenario, so their outputs can be compared directly):

```bash
./build/msf_localization_core/lkf_demo
./build/msf_localization_core/ekf_demo
./build/msf_localization_core/ukf_demo
./build/msf_localization_core/eskf_demo
```

---

## Testing

`msf_localization_core` has GoogleTest unit tests under `msf_localization_core/test`. They are built automatically when `libgtest-dev` is installed (disable with `-DBUILD_TESTING=OFF`):

```bash
colcon build --packages-select msf_localization_core
colcon test --packages-select msf_localization_core
colcon test-result --verbose
```

A single test binary can also be run directly, e.g. `./build/msf_localization_core/test_ekf --gtest_filter='*Jacobian*'`.

| Test | Covers |
|------|--------|
| `test_lkf` | Kinematic prediction, covariance propagation, process noise scaling with `dt`, update vs. the textbook Kalman update, convergence and tracking |
| `test_ekf` | Nonlinear motion model, analytic Jacobian vs. finite differences, yaw wrapping, update, tracking a curve and recovering from a wrong initial position |
| `test_ukf` | Sigma point parameters, agreement with the EKF where the model is linear / uncertainty is small, circular mean across ±π, update, singular covariance fallback, tracking |
| `test_eskf` | Quaternion propagation (also through pitch = 90°), error state Jacobian vs. finite differences, euler angle / rotation vector covariance conversion, update with injection and reset, tracking |
| `test_motion_model` | Angle wrapping, ZYX rotation, Euler rate matrix and its inverse, euler angles from a rotation matrix, kinematic propagation |
| `test_filter_creator` | Creating LKF / EKF / UKF / ESKF by name and rejecting unknown types |

In the Docker image the tests run with:

```bash
docker compose run --rm msf_localization bash -c \
  "colcon test --packages-select msf_localization_core && colcon test-result --verbose"
```

---

## Datasets

### KITTI Raw

- **Website:** [cvlibs.net/datasets/kitti/raw_data.php](https://www.cvlibs.net/datasets/kitti/raw_data.php)
- **Launch:** `ros2 launch msf_localization_ros2 kitti_raw.launch.py`

| Input | Topic | Message Type |
|---|---|---|
| IMU | `/kitti/oxts/imu` | `sensor_msgs/msg/Imu` |
| GNSS | `/kitti/oxts/gps/fix` | `sensor_msgs/msg/NavSatFix` |

**Results:** TBD

### FusionPortableV2

- **Website:** [fusionportable.github.io/dataset/fusionportable_v2](https://fusionportable.github.io/dataset/fusionportable_v2)
- **Launch:** `ros2 launch msf_localization_ros2 fusion_portable_v2.launch.py`

| Input | Topic | Message Type |
|---|---|---|
| IMU | `/stim300/imu/data_raw` | `sensor_msgs/msg/Imu` |
| GNSS | `/ins_3dm/gnss_right/fix` | `sensor_msgs/msg/NavSatFix` |

**Results:** TBD

### UrbanNav

- **Website:** [github.com/IPNL-POLYU/UrbanNavDataset](https://github.com/IPNL-POLYU/UrbanNavDataset)
- **Launch:** `ros2 launch msf_localization_ros2 urban_nav.launch.py`

| Input | Topic | Message Type |
|---|---|---|
| IMU | `/imu/data` | `sensor_msgs/msg/Imu` |
| GNSS | `/ublox_node/fix` | `sensor_msgs/msg/NavSatFix` |

**Results:** TBD

### Boreas

- **Website:** [boreas.utias.utoronto.ca](https://www.boreas.utias.utoronto.ca)
- **Launch:** `ros2 launch msf_localization_ros2 boreas.launch.py`

| Input | Topic | Message Type |
|---|---|---|
| IMU | `/boreas/applanix/imu` | `sensor_msgs/msg/Imu` |
| GNSS | `/boreas/applanix/gps/fix` | `sensor_msgs/msg/NavSatFix` |

> Boreas is not distributed as ROS bags. The Applanix IMU and GNSS data must first be converted to a ROS 2 bag with the topics above.

**Results:** TBD

---

## Design Goals

The project is being developed around several goals.

### 1. Modular Estimation Algorithms

Filtering algorithms should be independent of the ROS 2 interface.

```text
                ┌────────────────────----┐
                │ msf_localization_core  │
                │                        │
                │   Kalman Filters       │
                └─────────▲──────────----┘
                          │
                          │
                ┌─────────┴─────────----─┐
                │ msf_localization_ros2  │
                │                        │
                │   Subscribers          │
                │   Publishers           │
                │   Parameters           │
                │   Launch               │
                └───────────────────----─┘
```

### 2. Sensor Independence

The estimator should be capable of incorporating measurements from different sensor sources without tightly coupling the filtering implementation to a particular sensor driver.

### 3. Research and Development

The project is intended to make it straightforward to experiment with different:

- State representations
- Motion models
- Measurement models
- Kalman-filter variants
- Noise models
- Sensor combinations

### 4. Autonomous Vehicle Applications

The framework is particularly suitable for robotics and autonomous-vehicle localization research where GNSS, IMU and relative odometry sources need to be combined.

---

## License

This project is licensed under the **MIT License**.

See [LICENSE](LICENSE) for details.

---

## Author

**Ali Aydın Küçükçöllü**

---

## Acknowledgements

This project is developed as an educational and research-oriented framework for understanding and implementing multi-sensor state estimation techniques for robotics and autonomous vehicles.

---

## References

- Probabilistic Robotics
Sebastian Thrun, Wolfram Burgard, Dieter Fox.
MIT Press, 2005.

- State Estimation for Robotics
Timothy D. Barfoot.
Cambridge University Press, 2017.

---

**If you find this project useful, please consider giving it a ⭐ on GitHub.**
