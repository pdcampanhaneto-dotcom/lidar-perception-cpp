# LiDAR Perception — C++

Experimental LiDAR-only cone candidate detection for the UNICAMP E-Racing Driverless division.

**Version 0.4.0 — research prototype.** Tested with recorded point clouds; not validated for autonomous vehicle operation.

## Overview

This project implements a C++ perception pipeline using PCL and ROS 2. It compares MLESAC and Patchwork++ for ground segmentation while sharing the same Euclidean clustering and geometric candidate classifier. MLESAC remains the default; Patchwork++ is an experimental alternative.

```mermaid
flowchart TD
    A[Recorded XYZ / PointCloud2] --> B[PCL conversion and NaN removal]
    B --> C{Ground method}
    C --> D[ROI then MLESAC]
    C --> E[Patchwork++ with configurable ROI ordering]
    D --> F[Non-ground points in ROI]
    E --> F
    F --> G[Euclidean clustering]
    G --> H[Geometric candidate classification]
    H --> I[Candidate centroids]
    F --> J[ROS 2 obstacles topic]
    I --> K[ROS 2 detected cones topic]
```

## Documentation

| Guide | Contents |
|---|---|
| [01 — Environment Setup](docs/01_environment_setup.md) | Dependencies, dataset, compilation and execution |
| [02 — Pipeline Architecture](docs/02_pipeline_architecture.md) | Data structures, processing stages and source organization |
| [03 — Ground Segmentation](docs/03_ground_segmentation.md) | MLESAC, Patchwork++ and configuration rationale |
| [04 — Experimental Results](docs/04_experimental_results.md) | Methodology, benchmarks and qualitative evaluation |
| [05 — ROS 2 Integration](docs/05_ros2_integration.md) | Mocks, topics, QoS, parameters and RViz2 |
| [06 — Limitations and Future Work](docs/06_limitations_and_future_work.md) | Open issues and proposed validation roadmap |

## Quick start

Tested environment: Ubuntu 24.04 LTS, ROS 2 Jazzy, PCL 1.14.0, GCC 13.3, CMake 3.28.3 and C++20. See the environment guide for installation details. The clean-machine installation recipe has not yet been independently validated.

Clone into the expected workspace layout (skip cloning if the repository already exists):

```bash
mkdir -p ~/eracing/external
cd ~/eracing
git clone https://github.com/pdcampanhaneto-dotcom/lidar-perception-cpp.git ros2_ws
cd ros2_ws
git checkout v0.4.0
```

Install dependencies after installing ROS 2 Jazzy and configuring its apt repository:

```bash
sudo apt update
sudo apt install git build-essential cmake libpcl-dev libeigen3-dev \
    python3-numpy python3-colcon-common-extensions \
    ros-jazzy-rclcpp ros-jazzy-rclpy ros-jazzy-sensor-msgs \
    ros-jazzy-std-msgs ros-jazzy-pcl-conversions ros-jazzy-pcl-ros \
    ros-jazzy-sensor-msgs-py ros-jazzy-rviz2 ros-jazzy-launch \
    ros-jazzy-launch-ros ros-jazzy-ros2launch ros-jazzy-ament-cmake
```

Build the pinned external dependency outside the ROS workspace:

```bash
cd ~/eracing/external
git clone https://github.com/url-kaist/patchwork-plusplus.git
cd patchwork-plusplus
git checkout 3e6903a1d5537a4cc2ace897b0bbb98a92d6014c
cmake -S cpp -B cpp/build -DCMAKE_BUILD_TYPE=Release \
    -DINCLUDE_CPP_EXAMPLES=OFF -DBUILD_PATCHWORK_TESTS=OFF \
    -DUSE_SYSTEM_EIGEN3=ON
cmake --build cpp/build -j2
```

Patchwork++ v1.4.1 is currently required at build time even when running MLESAC. The system Eigen option is recommended, not confirmed as the original benchmark build option.

Obtain the 38 recorded XYZ `.npy` clouds from the team and place them directly in `~/eracing/ros2_ws/data/cones/`. The dataset is not included. For offline experiments, run `python3 tutorial_pcl/npy_to_pcd.py` from the workspace root to generate ASCII PCD files. ROS mocks use NPY directly.

```bash
cd ~/eracing/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select lidar_perception \
    --cmake-args -DCMAKE_BUILD_TYPE=Release \
    -DPATCHWORK_ROOT="$HOME/eracing/external/patchwork-plusplus"
source install/setup.bash
```

Run either configuration, stopping the first before starting the second:

```bash
# Default: MLESAC
ros2 launch lidar_perception perception.launch.py

# Experimental: Patchwork++ with ROI-first segmentation
ros2 launch lidar_perception perception.launch.py \
    ground_method:=patchwork roi_first:=true th_dist:=0.03
```

The launch starts the sequential mock, perception node and RViz2. Source the ROS and workspace setup files in each new terminal. Parameters are applied at startup; restart to change the effective algorithm configuration.

## ROS 2 interfaces

| Topic | Role | QoS |
|---|---|---|
| `/framingLIDAR` | Default sequential input | Reliable publisher, Best Effort subscriber |
| `/artificialLIDAR` | Alternative static input | Best Effort |
| `/lidar_obstacles` | Non-ground ROI points | Reliable output |
| `/detected_cones` | Candidate centroids | Reliable output |

All messages use `sensor_msgs/msg/PointCloud2`. Output headers preserve the input frame and timestamp. Mock frame: `lidar_frame`. The sequential mock nominally publishes at 0.5 Hz; the static mock at approximately 4.55 Hz. These are not processing throughput measurements.

## Experimental results

Controlled offline comparison: 38 clouds, five configurations, ten repetitions each (1,900 successful executions).

| Configuration | Mean pipeline time |
|---|---:|
| MLESAC | 9.24 ms |
| Patchwork++ 2 cm, full cloud first | 27.45 ms |
| Patchwork++ 3 cm, full cloud first | 26.20 ms |
| Patchwork++ 5 cm, full cloud first | 25.26 ms |
| Patchwork++ 3 cm, ROI first | 7.44 ms |

ROI-first Patchwork++ reduced mean offline pipeline time by approximately 19.5% relative to MLESAC in this experiment. This does not establish better detection accuracy. The separate temporal experiment (1,140 successful executions) found mean times of 8.53 ms for MLESAC, 7.80 ms for persistent Patchwork++ and 6.59 ms for reset Patchwork++.

In the persistent Patchwork++ ROS 2 replay, 390 successful processing summaries had a mean callback time of 13.89 ms and a maximum of 68.59 ms. There were 429 mock publication log entries; the difference is unresolved and is not a verified DDS packet-loss count. The nominal replay rate was only 0.5 Hz.

See the [experimental report](docs/04_experimental_results.md) and [archived CSV results](docs/results/) for methodology, timing definitions, candidate comparisons and limitations.

## Repository layout

```text
src/lidar_perception/              ROS 2 package
  include/lidar_perception/        Pipeline and Patchwork++ interfaces
  src/                            Processing and ROS 2 node
  scripts/                        Recorded-cloud publishers
  launch/                         Launch configuration
  rviz/                           Visualization configuration
tutorial_pcl/                     Standalone PCL experiments
  patchwork_experiment/           Comparisons and benchmarks
docs/                             Technical guides
  results/                        Archived experimental CSVs
data/                             Local dataset (not tracked)
```

## Limitations and next steps

- No annotated ground truth or validated precision, recall or localization error.
- Persistent Patchwork++ exhibits anomalous segmentation on some replayed frames; investigate adaptive state and ROI ordering.
- Communication gaps remain unresolved; add message-level tracing and diagnostics.
- Physical LiDAR, calibration, vehicle coordinate transforms and Jetson performance remain untested.
- XYZ-only processing; RNR is disabled because real intensity is unavailable.
- No camera fusion, color classification or cylindrical restoration in this prototype.
- Validate geometric thresholds and define acceptance criteria with the team before vehicle deployment.

See the [proposed roadmap](docs/06_limitations_and_future_work.md).

## Credits

Developed by Pedro Campanha Neto for UNICAMP E-Racing Driverless. Uses [Point Cloud Library](https://pointclouds.org/), [ROS 2](https://docs.ros.org/en/jazzy/) and [Patchwork++](https://github.com/url-kaist/patchwork-plusplus). The project's own distribution license should be confirmed with the team; external dependencies retain their respective licenses.
