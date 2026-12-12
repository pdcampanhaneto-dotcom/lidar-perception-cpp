# 01 — Environment Setup

## 1. Introduction

This guide describes how to reproduce the development environment for the preliminary LiDAR-only perception pipeline developed for UNICAMP E-Racing Driverless. The pipeline uses C++, PCL and ROS 2, with MLESAC and Patchwork++ as alternative ground segmentation methods.

The current prototype uses recorded XYZ point clouds. Physical LiDAR operation and deployment on the target embedded computer have not yet been validated.

## 2. Tested environment

| Component | Version |
|---|---|
| Operating system | Ubuntu 24.04 LTS |
| ROS 2 | Jazzy |
| GCC / G++ | 13.3 |
| CMake | 3.28.3 |
| PCL | 1.14 |
| C++ standard | C++20 |
| Patchwork++ | v1.4.1 |
| Build configuration | Release |

ROS 2 Jazzy must already be installed. For a fresh Ubuntu installation, follow the official [ROS 2 Jazzy installation instructions](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), including repository configuration, before continuing.

## 3. Workspace organization

The current scripts use the following directory layout:

```text
~/eracing/
├── external/
│   └── patchwork-plusplus/
└── ros2_ws/
    ├── data/cones/
    ├── docs/results/
    ├── src/lidar_perception/
    └── tutorial_pcl/patchwork_experiment/
```

```bash
mkdir -p ~/eracing/external
cd ~/eracing
git clone https://github.com/pdcampanhaneto-dotcom/lidar-perception-cpp.git ros2_ws
```

If the repository is private, authenticate with an authorized GitHub account. If the workspace already exists, do not clone over it. These instructions describe the upcoming v0.4.0 layout; the corresponding changes must be published before a fresh clone contains them.

Keep the external dependency outside the ROS workspace. Do not commit external repositories, build artifacts or recorded point clouds to the perception repository.

## 4. System dependencies

```bash
sudo apt update
sudo apt install \
    git build-essential cmake libpcl-dev libeigen3-dev \
    python3-numpy python3-colcon-common-extensions \
    ros-jazzy-rclcpp ros-jazzy-rclpy \
    ros-jazzy-sensor-msgs ros-jazzy-std-msgs \
    ros-jazzy-pcl-conversions ros-jazzy-pcl-ros \
    ros-jazzy-sensor-msgs-py ros-jazzy-rviz2 \
    ros-jazzy-launch ros-jazzy-launch-ros ros-jazzy-ros2launch \
    ros-jazzy-ament-cmake
```

```bash
source /opt/ros/jazzy/setup.bash
g++ --version
cmake --version
pkg-config --modversion pcl_common
printenv ROS_DISTRO
```

PCL provides point cloud data structures, filtering, sample consensus, clustering and visualization. Eigen provides matrix operations and the interface used by Patchwork++. NumPy is used by the recorded-data publishers and conversion script.

## 5. Patchwork++ installation

The external dependency is pinned to commit `3e6903a1d5537a4cc2ace897b0bbb98a92d6014c` (v1.4.1).

```bash
cd ~/eracing/external
git clone https://github.com/url-kaist/patchwork-plusplus.git
cd patchwork-plusplus
git checkout 3e6903a1d5537a4cc2ace897b0bbb98a92d6014c
```

A detached HEAD is expected when checking out a specific commit.

Configure and build the C++ library:

```bash
cmake -S cpp -B cpp/build \
    -DCMAKE_BUILD_TYPE=Release \
    -DINCLUDE_CPP_EXAMPLES=OFF \
    -DBUILD_PATCHWORK_TESTS=OFF \
    -DUSE_SYSTEM_EIGEN3=ON
cmake --build cpp/build -j2
```

The system Eigen option is recommended here to use the same installed Eigen dependency as the perception package. The original build cache confirms Release mode and disabled Patchwork tests, but does not establish the original Eigen option. This clean-install recipe must therefore be verified on a fresh environment. The upstream build can fetch Eigen if the system target is unavailable. Open3D examples are unnecessary for our PCL-based visualization. TBB is optional for classic Patchwork and is not required by Patchwork++.

Verify the required static libraries:

```bash
test -f cpp/build/patchworkpp/libground_seg_cores.a && echo 'Core library OK'
test -f cpp/build/common/libground_seg_common.a && echo 'Common library OK'
git describe --tags --always
```

The current perception package links both static libraries and uses the upstream headers under `cpp/patchworkpp/include` and `cpp/common/include`. No system-wide Patchwork++ installation is required. Both libraries are currently mandatory at build time, even if MLESAC is selected at runtime.

## 6. Dataset preparation

Obtain the recorded dataset from the team and place its 38 `.npy` files directly in `~/eracing/ros2_ws/data/cones/`. The dataset is not distributed with the repository.

```bash
cd ~/eracing/ros2_ws
mkdir -p data/cones
find data/cones -maxdepth 1 -name '*.npy' | wc -l
```

The recorded arrays contain XYZ coordinates. ROS 2 mocks consume the NumPy files directly. Standalone PCL experiments consume PCD files.

```bash
python3 tutorial_pcl/npy_to_pcd.py
find data/cones -maxdepth 1 -name '*.pcd' | wc -l
```

The converter recursively searches `~/eracing/ros2_ws/data`, writes the first three columns as XYZ in ASCII PCD v0.7 format, and saves each PCD next to its original NPY. Existing PCD files with matching names are overwritten. It assumes valid arrays with at least three columns. Intensity and original acquisition timestamps are not preserved.

## 7. Building the ROS 2 package

```bash
cd ~/eracing/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install \
    --packages-select lidar_perception \
    --cmake-args -DCMAKE_BUILD_TYPE=Release \
    -DPATCHWORK_ROOT="$HOME/eracing/external/patchwork-plusplus"
source install/setup.bash
ros2 pkg executables lidar_perception
```

Expected executable: `lidar_perception lidar_node`.

Source both setup files in every new terminal used to run the package. If compilation fails, resolve the error before running the executable: a previously installed binary may otherwise still be available.

## 8. Building standalone experiments

```bash
cd ~/eracing/ros2_ws/tutorial_pcl/patchwork_experiment
cmake -S . -B build \
    -DCMAKE_BUILD_TYPE=Release \
    -DPATCHWORK_ROOT="$HOME/eracing/external/patchwork-plusplus"
cmake --build build -j2
```

| Executable | Purpose |
|---|---|
| `patchwork_test` | Initial Patchwork++ segmentation experiment |
| `compare_ground` | Visual comparison with MLESAC |
| `benchmark_ground` | Repeated offline comparison across recorded clouds |
| `benchmark_temporal` | Evaluation of persistent estimator behavior |
| `validate_candidates` | Visual inspection of associated and exclusive cone candidates |

Example commands:

```bash
./build/compare_ground ../../data/cones/conesPC20.pcd 0.03
./build/benchmark_ground ../../data/cones 10
```

The second command runs the five experimental configurations ten times per cloud. With 38 valid clouds, this produces 1,900 measurements. Generated CSV files are written in the working directory and may overwrite earlier runs. Preserved benchmark results are stored separately under `docs/results/`.

## 9. Running the perception pipeline

### 9.1 Default MLESAC pipeline

```bash
cd ~/eracing/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch lidar_perception perception.launch.py
```

### 9.2 Patchwork++ pipeline

```bash
ros2 launch lidar_perception perception.launch.py \
    ground_method:=patchwork roi_first:=true th_dist:=0.03
```

| Launch argument | Default |
|---|---|
| `input_topic` | `/framingLIDAR` |
| `ground_method` | `mlesac` |
| `roi_first` | `true` |
| `th_dist` | `0.03` m |
| `sensor_height` | `0.716` m |
| `min_range` | `0.5` m |
| `max_range` | `20.0` m |
| `use_mock` | `true` |
| `use_rviz` | `true` |

Patchwork++ parameters are read at startup. Restart the node to change the active configuration. RNR remains disabled because the pipeline has no real intensity data. The sensor height is a preliminary experimental value, not a verified calibration for the vehicle.

### 9.3 Static mock (manual execution)

In one terminal:

```bash
cd ~/eracing/ros2_ws
source /opt/ros/jazzy/setup.bash
python3 src/lidar_perception/scripts/artificial_lidar.py data/cones/conesPC20.npy
```

In another terminal:

```bash
cd ~/eracing/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch lidar_perception perception.launch.py \
    input_topic:=/artificialLIDAR use_mock:=false ground_method:=patchwork
```

The static mock loads a single cloud once and republishes it every 0.22 s (nominally 4.55 Hz), using Best Effort QoS.

### 9.4 Sequential mock (manual execution)

```bash
cd ~/eracing/ros2_ws
source /opt/ros/jazzy/setup.bash
python3 src/lidar_perception/scripts/artificial_framing_lidar.py \
    --ros-args -p period:=2.0 -p loop:=false
```

Run the perception launch in a separate terminal with `use_mock:=false` to avoid starting a second publisher. The sequential mock uses Reliable QoS, loads each file when publishing and sorts filenames lexicographically. This ordering is not guaranteed to reproduce acquisition chronology. The default period is 2 s (0.5 Hz), and looping is enabled by default. Both mocks generate new ROS timestamps and use `lidar_frame`.

### 9.5 Verification and visualization

```bash
ros2 topic list
ros2 topic info /framingLIDAR --verbose
ros2 topic hz /framingLIDAR
```

In a separate terminal:

```bash
ros2 topic hz /detected_cones
```

The node subscribes using SensorDataQoS (Best Effort) and publishes `/lidar_obstacles` and `/detected_cones` using Reliable QoS. The RViz configuration displays the raw cloud, remaining obstacles and cone centroids. Use `lidar_frame` as the fixed frame. Disable the raw cloud display to inspect segmentation results more clearly.

## 10. Troubleshooting

| Symptom | Action |
|---|---|
| Patchwork++ library not found | Check both static library paths and `PATCHWORK_ROOT`. |
| ROS package not found | Source ROS Jazzy and the workspace overlay after a successful build. |
| No recorded clouds found | Check `data/cones/` and the `.npy` extension. |
| Incompatible reliability QoS | Check endpoint QoS with `ros2 topic info --verbose`; use Best Effort for a subscriber receiving a Best Effort publisher. |
| RViz shows no cloud | Check topic remapping, display QoS, message frame and fixed frame. |
| RViz reports no TF data | The prototype does not publish a TF tree. Identical input and fixed frames can still be visualized; integration with other vehicle frames requires valid transforms. |
| Observed rate below nominal | Compare input and output rates and callback logs; CLI subscribers can also miss messages. Do not infer algorithm throughput from mock frequency. |
| Build fails but node still starts | An older installed executable may be running. Fix the build first. |

## 11. Reproducibility limitations

The environment and individual components were tested during development, but this complete installation procedure has not yet been independently executed on a clean machine. The current dataset has no manually annotated ground truth. The mock publication rate is not a real-time vehicle benchmark. Hardware calibration, physical LiDAR integration, camera fusion and embedded-platform validation remain future work.
