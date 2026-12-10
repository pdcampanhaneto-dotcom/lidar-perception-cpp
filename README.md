# LiDAR Perception — C++

A preliminary LiDAR-only cone detection pipeline developed for the Driverless division of the UNICAMP E-Racing team.

## Overview

This project explores the implementation of a LiDAR perception pipeline in C++ using the Point Cloud Library (PCL) and ROS 2.

The current version processes previously recorded point clouds and estimates the spatial positions of cone candidates without relying on camera data.

## Processing Pipeline

1. Point cloud acquisition
2. Region of Interest (ROI) filtering
3. Ground removal using MLESAC
4. Euclidean cluster extraction
5. Geometric cone candidate classification
6. Centroid extraction
7. ROS 2 publication and RViz2 visualization

## Technologies

- C++
- Python
- ROS 2 Jazzy
- Point Cloud Library (PCL 1.14)
- NumPy
- CMake
- RViz2
- Ubuntu 24.04 LTS

## Repository Structure

- `tutorial_pcl/`: standalone PCL experiments, offline pipeline and benchmarking tools.
- `src/lidar_perception/`: ROS 2 perception package.
- `src/lidar_perception/scripts/`: artificial LiDAR publishers.
- `src/lidar_perception/launch/`: ROS 2 launch configuration.
- `src/lidar_perception/rviz/`: visualization configuration.
- `data/cones/`: local point cloud dataset, not included in the repository.

## Dependencies

```bash
sudo apt update

sudo apt install \
    build-essential \
    cmake \
    libpcl-dev \
    python3-numpy \
    python3-colcon-common-extensions \
    ros-jazzy-pcl-conversions \
    ros-jazzy-pcl-ros \
    ros-jazzy-sensor-msgs-py \
    ros-jazzy-rviz2
```

## Build

From the ROS 2 workspace root:

```bash
source /opt/ros/jazzy/setup.bash

colcon build --symlink-install \
    --packages-select lidar_perception \
    --cmake-args -DCMAKE_BUILD_TYPE=Release

source install/setup.bash
```

## Dataset

The artificial LiDAR publisher uses recorded NumPy point clouds containing XYZ coordinates.

Place the dataset in:

```text
~/eracing/ros2_ws/data/cones/
```

The current dataset contains 38 point clouds.

## Running the Pipeline

```bash
ros2 launch lidar_perception perception.launch.py
```

The launch file starts the sequential artificial LiDAR publisher, the C++ perception node and RViz2.

## ROS 2 Topics

| Topic | Description |
|---|---|
| `/framingLIDAR` | Sequential input point clouds |
| `/lidar_obstacles` | Points remaining after ROI filtering and ground removal |
| `/detected_cones` | Detected cone candidate centroids |

The current sequential mock and perception subscriber use Reliable QoS.

## Preliminary Results

### Offline benchmark

| Metric | Result |
|---|---:|
| Point clouds processed | 38/38 |
| Mean processing time | 10.78 ms |
| Median processing time | 9.74 ms |
| Minimum processing time | 8.12 ms |
| Maximum processing time | 24.49 ms |
| Theoretical processing rate | 92.75 Hz |
| Cone candidates per cloud | 4–9 |

### ROS 2 integration

In the latest observed sequential test, 28 out of 28 published frames were processed using Reliable QoS.

The observed processing times ranged from 8.80 ms to 34.48 ms.

These results are preliminary and do not represent validated detection accuracy or sustained real-time throughput on the vehicle.

## Current Limitations

- No validation against manually annotated ground truth.
- No physical LiDAR integration test yet.
- No camera fusion or color classification.
- QoS configuration is not yet parameterized.
- The static Best Effort mock is incompatible with the current Reliable subscriber unless its QoS is adjusted.
- Geometric thresholds require further validation under different track conditions.
- Performance on the target embedded platform remains untested.

## Future Work

- Investigate Patchwork++ for ground segmentation.
- Compare Patchwork++ and MLESAC using the same dataset.
- Evaluate detection precision, recall and localization error.
- Parameterize ROI, clustering and geometric thresholds.
- Parameterize ROS 2 QoS settings.
- Integrate the physical LiDAR.
- Benchmark on the target embedded platform.
- Integrate camera-based cone classification.

## Project Status

Version 0.3.0 — Preliminary LiDAR-only perception prototype.

Developed by Pedro Campanha Neto for UNICAMP E-Racing Driverless.
