# 05 — ROS 2 Integration

## 1. Purpose and scope

This document describes the ROS 2 integration of the preliminary UNICAMP E-Racing Driverless LiDAR-only perception prototype (v0.4.0 development version). The tested environment is Ubuntu 24.04 and ROS 2 Jazzy. Recorded XYZ clouds substitute for the physical sensor. Vehicle integration has not yet been validated.

See [Environment Setup](01_environment_setup.md), [Pipeline Architecture](02_pipeline_architecture.md), [Ground Segmentation](03_ground_segmentation.md), and [Experimental Results](04_experimental_results.md) for complementary information.

## 2. Communication architecture

ROS 2 decouples producers and consumers through named topics. The publisher does not call the perception algorithm directly; the executor invokes the subscriber callback when a message is available.

```mermaid
flowchart TD
    A[Recorded NPY clouds] --> B[Sequential Python mock]
    B -->|framingLIDAR / PointCloud2| C[C++ lidar_perception_node]
    C --> D[ROI and ground segmentation]
    D --> E[Euclidean clustering and geometric classification]
    D -->|lidar_obstacles| F[RViz2]
    E -->|detected_cones| F
    B -->|Raw cloud| F
```

The node's native subscription name is `artificialLIDAR`. The launch file remaps it to `/framingLIDAR` by default. Remapping changes the communication endpoint, not the perception algorithm.

| Topic (default launch) | Type | Meaning |
|---|---|---|
| `/framingLIDAR` | `sensor_msgs/msg/PointCloud2` | Sequential recorded XYZ cloud |
| `/lidar_obstacles` | `sensor_msgs/msg/PointCloud2` | Non-ground points inside the ROI |
| `/detected_cones` | `sensor_msgs/msg/PointCloud2` | One XYZ centroid per accepted candidate |

The output is not a semantic cone message: it contains no color, confidence, tracking ID or covariance. A centroid is not necessarily the physical center of the cone base.

## 3. PointCloud2 and coordinate frames

`PointCloud2` represents point records as binary data with metadata describing their fields, dimensions, byte layout and density. The mocks use `sensor_msgs_py.point_cloud2.create_cloud_xyz32` to encode three float32 coordinates per point. Coordinates are interpreted in metres.

Each mock constructs a header with the current ROS clock timestamp and `frame_id = lidar_frame`. These timestamps represent replay publication, not original sensor acquisition. The C++ node converts the message with `pcl::fromROSMsg` into `pcl::PointCloud<pcl::PointXYZ>` and converts outputs back with `pcl::toROSMsg`. Both output headers are copied from the input message.

No coordinate transformation is performed. The ROI assumes the coordinate convention used by the recorded dataset (forward along positive Y, vertical along Z). Verify the physical sensor convention and mounting before using these limits on the car. The current representation discards intensity; Patchwork++ RNR is therefore disabled.

## 4. Artificial LiDAR publishers

Both scripts are located in `src/lidar_perception/scripts/`.

### 4.1 Static mock — artificial_lidar.py

Loads one NPY file at initialization, validates that it is a two-dimensional array with at least three columns, and converts its first three columns to contiguous float32 XYZ data. A timer publishes the same cloud every 0.22 s (nominally 4.55 Hz) on `/artificialLIDAR`, using the sensor-data QoS profile.

In separate terminals, source ROS 2 and the workspace as appropriate:

```bash
cd ~/eracing/ros2_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run lidar_perception lidar_node
```

```bash
cd ~/eracing/ros2_ws
source /opt/ros/jazzy/setup.bash
python3 src/lidar_perception/scripts/artificial_lidar.py data/cones/conesPC20.npy
```

The script expects exactly one positional filename and initializes rclpy with an empty argument list. Do not assume it supports arbitrary ROS command-line remappings.

### 4.2 Sequential mock — artificial_framing_lidar.py

Discovers `*.npy` files in a directory, sorts their names lexicographically, loads one file per timer callback, converts XYZ to float32 and publishes on `/framingLIDAR`. It logs the frame index, filename and point count. The publisher uses Reliable QoS with depth 10.

| Startup parameter | Default | Meaning |
|---|---|---|
| `data_dir` | `~/eracing/ros2_ws/data/cones` (expanded by Python) | Dataset directory |
| `period` | `2.0` | Publication interval in seconds |
| `loop` | `true` | Restart after the last file |

Example of manual replay without looping:

```bash
cd ~/eracing/ros2_ws
source /opt/ros/jazzy/setup.bash
python3 src/lidar_perception/scripts/artificial_framing_lidar.py \
  --ros-args -p data_dir:="$HOME/eracing/ros2_ws/data/cones" \
  -p period:=2.0 -p loop:=false
```

Run the subscriber separately with:

```bash
ros2 run lidar_perception lidar_node --ros-args \
  -r /artificialLIDAR:=/framingLIDAR
```

The default nominal replay frequency is 0.5 Hz. Lexicographic filename order is not necessarily acquisition order. The replay does not reproduce original timestamps or vehicle motion. The sequential mock assumes valid array dimensions and does not perform the same explicit shape validation as the static mock. Parameters are read at startup.

## 5. C++ node and callback lifecycle

`src/lidar_perception/src/lidar_node.cpp` defines `LidarNode`, derived from `rclcpp::Node`, with node name `lidar_perception_node`. Its constructor declares parameters, validates the method, creates the optional persistent Patchwork++ estimator, and initializes subscriptions and publishers. `rclcpp::spin` dispatches callbacks.

For each input message:

1. Start a steady-clock timer and convert ROS data to PCL.
2. Mark the cloud as potentially non-dense and remove invalid XYZ points.
3. Compute the ROI.
4. Select MLESAC on the ROI, Patchwork++ on the ROI, or Patchwork++ on the full cloud followed by ROI filtering.
5. Extract Euclidean clusters and classify geometric cone candidates when obstacles are nonempty.
6. Publish candidate centroids and obstacle points with the original header.
7. Log point counts and processing times.

The ROI is computed even in full-cloud-first mode, for reporting. The full-cloud-first branch filters the non-ground result again. The same clustering and classifier are shared by both segmenters.

`PatchworkGround` owns a `std::unique_ptr<patchwork::PatchWorkpp>`. It is created once when Patchwork++ is selected and reused between callbacks, preserving adaptive state. Restarting the node resets that state. The MLESAC path uses the original pipeline functions.

Segmentation exceptions are caught; a null obstacle result causes both output topics to receive empty clouds and a warning is logged. A valid empty obstacle cloud also produces empty outputs, but is not necessarily a failure. Consumers cannot distinguish these cases from the cloud alone. A separate diagnostic/status interface is recommended. Other callback failures are not covered by this segmentation-specific handler.

## 6. Quality of Service (QoS)

QoS controls communication policies rather than algorithm accuracy. Reliability compatibility is particularly important: a Best Effort publisher cannot satisfy a Reliable subscriber, whereas a Reliable publisher can communicate with a Best Effort subscriber.

| Endpoint | Reliability | History depth |
|---|---|---|
| Static mock publisher | Best Effort | 5 (sensor-data profile) |
| Sequential mock publisher | Reliable | 10 |
| C++ input subscriber | Best Effort | 5 (SensorDataQoS) |
| C++ output publishers | Reliable | 10 |

The final input subscription uses `rclcpp::SensorDataQoS()`. This differs from the earlier v0.3.0 Reliable-subscriber configuration. Both mocks are reliability-compatible with the final subscriber, but the sequential publisher's Reliable policy does not guarantee delivery to a Best Effort subscriber. The profiles use volatile durability and keep-last history under their standard defaults.

Best Effort is often suitable for high-rate sensors where fresh observations matter more than retransmission. Reliable communication may be useful for controlled offline replay, but queueing and resource constraints still matter. The current QoS settings are hard-coded, not launch parameters.

Inspect actual discovered endpoints rather than assuming the configuration:

```bash
ros2 topic info /framingLIDAR --verbose
ros2 topic info /detected_cones --verbose
ros2 topic info /lidar_obstacles --verbose
```

## 7. Node parameters and launch arguments

Parameters configure the node at construction. The launch file converts numeric and boolean arguments to their proper types using `ParameterValue`.

| Launch argument | Node parameter | Default |
|---|---|---|
| `ground_method` | `ground_method` | `mlesac` |
| `roi_first` | `patchwork.roi_first` | `true` |
| `th_dist` | `patchwork.th_dist` | `0.03` m |
| `sensor_height` | `patchwork.sensor_height` | `0.716` m |
| `min_range` | `patchwork.min_range` | `0.5` m |
| `max_range` | `patchwork.max_range` | `20.0` m |
| — | `patchwork.enable_rnr` | `false` (fixed by launch) |
| `input_topic` | — (remapping) | `/framingLIDAR` |
| `use_mock` | — (launch condition) | `true` |
| `use_rviz` | — (launch condition) | `true` |

The accepted method names are `mlesac` and `patchwork`. ROI ordering and Patchwork++ numeric settings affect the Patchwork++ branch, not the MLESAC thresholds. The wrapper validates finite numeric parameters, positive height and threshold, and valid range bounds when instantiated. The node rejects enabled RNR because the cloud contains no real intensity.

The sensor height is a preliminary estimate from recorded data, not a verified mounting calibration. The 3 cm threshold and ROI-first mode are experimental choices.

Inspect parameters with:

```bash
ros2 param list /lidar_perception_node
ros2 param get /lidar_perception_node ground_method
ros2 param dump /lidar_perception_node
```

There is no dynamic reconfiguration callback. A successful `ros2 param set` does not imply the cached algorithm configuration has changed. Restart with the desired parameters. The launch file does not expose the mock's directory, period or loop arguments; run the mock separately for custom replay settings.

## 8. Build and launch

From the workspace root, after building the pinned Patchwork++ dependency (see document 01):

```bash
cd ~/eracing/ros2_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select lidar_perception \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

The package currently requires Patchwork++ static libraries even when MLESAC is selected at runtime. The launch, RViz and scripts directories are installed into the package share directory.

Default MLESAC run:

```bash
ros2 launch lidar_perception perception.launch.py
```

Experimental Patchwork++ run:

```bash
ros2 launch lidar_perception perception.launch.py \
  ground_method:=patchwork roi_first:=true th_dist:=0.03
```

Full-cloud-first comparison without RViz:

```bash
ros2 launch lidar_perception perception.launch.py \
  ground_method:=patchwork roi_first:=false use_rviz:=false
```

For a separately running sequential mock, use `use_mock:=false`. Avoid starting two publishers on the same input topic unintentionally. To inspect available launch arguments:

```bash
ros2 launch lidar_perception perception.launch.py --show-args
```

## 9. RViz2 visualization

The saved configuration is `src/lidar_perception/rviz/perception.rviz`. The launch starts RViz with this configuration and remaps `/artificialLIDAR` to the selected input topic.

Set Global Options > Fixed Frame to `lidar_frame` for recorded data. Use three PointCloud2 displays:

| Display | Topic | Suggested appearance | Reliability |
|---|---|---|---|
| Raw LiDAR | `/framingLIDAR` | Gray points | Best Effort |
| Obstacles | `/lidar_obstacles` | Red points, 3 pixels | Reliable |
| Detected Cones | `/detected_cones` | Larger green spheres | Reliable |

The green spheres represent centroid markers rendered by the display, not physical cone geometry. Disable Raw LiDAR temporarily to inspect residual ground points and detections. Save configuration changes to the source RViz file and rebuild/source as needed.

No TF broadcaster is included. A missing-TF warning can occur even when same-frame clouds are visible. A physical vehicle deployment needs a validated transform tree and appropriate fixed frame; do not hide a real frame mismatch by simply renaming headers.

## 10. Monitoring and timing

```bash
ros2 node list
ros2 node info /lidar_perception_node
ros2 topic list -t
ros2 topic hz /framingLIDAR
ros2 topic hz /detected_cones
ros2 topic bw /framingLIDAR
```

Run frequency measurements in separate terminals. These commands measure what their own subscribers observe; they are not a direct measurement of publisher delivery to the perception node. Additional subscribers and visualization can affect resource use.

The callback logs `Ground` and `Total` using `std::chrono::steady_clock`. Ground includes the selected segmentation call (including PCL/Eigen conversion for Patchwork++) and, in full-cloud-first mode, the subsequent ROI filter. Total includes conversion, preprocessing, segmentation, clustering, classification and publication calls. It excludes waiting before callback execution, downstream DDS delivery, RViz rendering and the final log call. Failed segmentation callbacks return before the normal timing log.

In the observed Patchwork++ ROI-first replay, input and output observation rates were approximately 0.463 Hz and 0.466 Hz, respectively, versus a nominal 0.5 Hz. The recorded launch log contained 429 mock publication records and 390 normal processing records. This is a count comparison, not a verified packet-loss rate. The average logged callback time was 13.89 ms (maximum 68.59 ms), with average Ground time 3.57 ms. These measurements do not establish sustained vehicle throughput or end-to-end latency.

Some repeated clouds produced unusually large obstacle sets. Investigate adaptive state, ROI ordering and ground geometry before interpreting these as confirmed causes. See [Experimental Results](04_experimental_results.md).

## 11. Troubleshooting

| Symptom | Checks |
|---|---|
| Package not found | Source Jazzy, build the package, source `install/setup.bash` in each terminal. |
| Patchwork++ library missing | Verify the pinned external build and `PATCHWORK_ROOT`; check both required static libraries. |
| No recorded clouds found | Verify `data_dir`, extraction and `.npy` files. |
| No input callbacks | Check topic remapping, endpoint discovery, QoS and publisher logs. |
| RViz reliability warning | Set the display reliability compatible with the actual publisher. |
| No visible cloud | Check fixed frame, message frame, topic, display status and point size. |
| Empty outputs | Check segmentation warnings, ROI limits, coordinate convention and actual obstacles. |
| Irregular frequency | Compare publisher and callback records, inspect QoS, queues, CPU load and DDS configuration. Repeat without RViz. |
| Parameter change has no effect | Restart the node with the desired startup configuration. |

Do not assume a DDS fault merely because the observed rate is below the timer rate. Add per-frame identifiers and counters to distinguish publication, receipt, processing and output; measure with consistent observation windows and repeat controlled tests.

## 12. Future physical LiDAR integration

The following command is an illustrative remapping for the previously used team driver topic, not a validated vehicle procedure:

```bash
ros2 launch lidar_perception perception.launch.py \
  use_mock:=false input_topic:=/ch/lslidar_point_cloud \
  ground_method:=mlesac
```

First start the appropriate physical driver independently. Verify its actual topic name, message type, QoS, fields, units, timestamps, coordinate frame and calibration. Adapt ROI and sensor height to the real mounting; provide calibrated TF transforms and update RViz. Retain real intensity if RNR is to be investigated, which requires changes to the current XYZ-only representation and validation logic.

Before vehicle deployment, benchmark on the target embedded platform at realistic sensor rates, measure end-to-end latency and delivery, validate detection against annotated data, and define diagnostics and safe handling of stale or missing detections. Camera fusion, cone color and tracking are outside the current prototype.

## 13. Source basis

This document describes the reviewed development versions of `lidar_node.cpp`, `patchwork_ground.hpp`, `patchwork_ground.cpp`, `perception.launch.py`, both artificial LiDAR scripts, the package CMake configuration, and the recorded replay results. Commands are based on that implementation; a fresh installation and physical sensor run have not been performed as part of writing this document.
