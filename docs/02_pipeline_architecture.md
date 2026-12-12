# 02 — Pipeline Architecture

## 1. Purpose and scope

This document explains the C++ LiDAR-only perception prototype developed for UNICAMP E-Racing Driverless. Its purpose is to transform an XYZ point cloud into a set of geometric cone candidates and publish their estimated positions through ROS 2. Read [01 — Environment Setup](01_environment_setup.md) before building the project.

The implementation is a preliminary detector, not a complete autonomous driving perception system. It does not identify cone colors, track objects, fuse camera measurements or guarantee that every candidate is a real cone.

## 2. Processing flow

```mermaid
flowchart TD
    A[ROS 2 PointCloud2] --> B[Convert to PCL and remove invalid points]
    B --> C{Ground method}
    C -->|MLESAC| D[ROI then global plane removal]
    C -->|Patchwork++ ROI first| E[ROI then local ground segmentation]
    C -->|Patchwork++ full cloud| F[Local ground segmentation then ROI]
    D --> G[Non-ground points inside ROI]
    E --> G
    F --> G
    G --> H[Euclidean clustering]
    H --> I[Geometric candidate classification]
    I --> J[Candidate centroids]
    G --> K[/lidar_obstacles/]
    J --> L[/detected_cones/]
```

Both segmenters feed the same clustering and classification functions. This separation makes it possible to investigate ground segmentation without simultaneously changing the downstream detector. MLESAC remains the default; Patchwork++ is an experimental alternative.

## 3. Source organization

Paths below are relative to `src/lidar_perception/`.

| File | Responsibility |
|---|---|
| `include/lidar_perception/pipeline.hpp` | Shared point and cloud types, candidate structure and algorithm declarations |
| `src/pipeline.cpp` | ROI, MLESAC, Euclidean clustering and geometric classification |
| `include/lidar_perception/patchwork_ground.hpp` | Patchwork configuration and wrapper interface |
| `src/patchwork_ground.cpp` | Eigen conversion, estimator ownership and non-ground extraction |
| `src/lidar_node.cpp` | ROS parameters, subscriptions, orchestration, publication and timing |
| `scripts/artificial_lidar.py` | Repeated publication of one recorded cloud |
| `scripts/artificial_framing_lidar.py` | Sequential publication of recorded clouds |
| `launch/perception.launch.py` | Startup configuration and topic remapping |
| `rviz/perception.rviz` | Visualization configuration |
| `CMakeLists.txt`, `package.xml` | Compilation, linking and package dependencies |

The standalone programs under `tutorial_pcl/patchwork_experiment/` reuse `pipeline.cpp` for comparative experiments. This avoids maintaining a separate implementation of the downstream detector for each ground method.

## 4. Data representation and C++ ownership

The shared header defines:

```cpp
using Point = pcl::PointXYZ;
using Cloud = pcl::PointCloud<Point>;

struct Cone
{
    Point centroid;
    float width;
    float depth;
    float height;
    std::size_t point_count;
};
```

`PointXYZ` stores Cartesian coordinates, not intensity or color. `Cloud` stores a collection of points and associated cloud metadata. Coordinates are treated as meters in the LiDAR frame.

The pipeline interface is:

```cpp
Cloud::Ptr filterROI(const Cloud::ConstPtr& input);
Cloud::Ptr removeGround(const Cloud::ConstPtr& input);
std::vector<pcl::PointIndices> extractClusters(
    const Cloud::ConstPtr& input);
std::vector<Cone> detectCones(
    const Cloud::ConstPtr& input,
    const std::vector<pcl::PointIndices>& clusters);
```

`Cloud::Ptr` is a shared pointer to a mutable cloud; `Cloud::ConstPtr` provides read-only access to the cloud. Passing a const reference to the pointer avoids copying the point array and expresses that the algorithm does not modify its input through that pointer. Filtering still allocates new output clouds. The classifier also copies each cluster into a temporary cloud, so the implementation is not zero-copy.

`pcl::PointIndices` stores indices into the input cloud, rather than copies of its points. Always pass the same obstacle cloud used to extract the clusters into `detectCones`; indices are not transferable to a different cloud.

## 5. Acquisition and preprocessing

The ROS subscriber receives `sensor_msgs::msg::PointCloud2`. The callback allocates a PCL cloud and calls `pcl::fromROSMsg(*msg, *cloud)`. It sets `is_dense = false` before calling `pcl::removeNaNFromPointCloud` in place, ensuring that invalid coordinates are checked rather than trusting the incoming density flag.

The current conversion keeps XYZ only. The node does not transform coordinates to a vehicle or world frame. All subsequent geometric thresholds therefore depend on the input coordinate convention and sensor mounting.

The static mock loads one NumPy file and publishes it repeatedly at a nominal 0.22 s period. The sequential mock loads one file per timer callback, with a default period of 2 s and looping enabled. It sorts filenames lexicographically; this is not evidence of chronological acquisition order. Both generate new ROS timestamps and use `lidar_frame`.

## 6. Region of Interest (ROI)

`filterROI` uses `pcl::CropBox<Point>` to retain points inside an axis-aligned box.

| Axis | Minimum (m) | Maximum (m) |
|---|---:|---:|
| X | -1.5 | 1.5 |
| Y | 1.2 | 7.0 |
| Z | -10.0 | 10.0 |

The selected region is 3 m wide in X and 5.8 m long in Y. The prototype assumes that positive Y is the relevant forward direction in these recorded clouds. Verify this convention on the physical sensor rather than assuming the standard vehicle frame has the same axes.

Cropping reduces computation and excludes points outside the area of interest. The wide Z bounds impose little vertical restriction in the tested scene. The values are currently hard-coded; they are not ROS parameters. A cone outside the ROI cannot be detected, and a cone crossing its boundary may be partially clipped.

The callback computes the ROI even in full-cloud Patchwork++ mode, because it also reports the ROI point count. In that mode the non-ground output is cropped again after segmentation.

## 7. Ground segmentation

### 7.1 MLESAC

`removeGround` uses PCL's sample-consensus plane segmentation. The plane model is `ax + by + cz + d = 0`. Its normal is constrained to be approximately parallel to the Z axis by using `SACMODEL_PERPENDICULAR_PLANE` and the axis `(0, 0, 1)`.

| Setting | Value |
|---|---|
| Estimation method | `SAC_MLESAC` |
| Coefficient optimization | Enabled |
| Angular tolerance | 0.174533 rad (approximately 10 degrees) |
| Maximum iterations | 500 |
| Distance threshold | 0.03 m |

MLESAC uses a likelihood-based model selection criterion. Once PCL returns plane inliers, `pcl::ExtractIndices` with `setNegative(true)` retains the complement. These remaining points are potential obstacles, not necessarily cones.

The function returns `nullptr` when fewer than three input points are available or no plane inliers are found. A valid empty output is distinct from failure. The global-plane assumption is simple and useful as a baseline, but uneven terrain can leave ground residues or remove obstacle points.

### 7.2 Patchwork++ wrapper

`PatchworkGround` isolates the external library from the rest of the pipeline. `PatchworkConfig` supplies the sensor height, distance threshold, minimum and maximum ranges, and RNR setting. The constructor validates finite numerical values, positive height and threshold, and consistent range bounds.

| Configuration | Default |
|---|---:|
| Sensor height | 0.716 m |
| `th_dist` | 0.03 m |
| Minimum range | 0.5 m |
| Maximum range | 20.0 m |
| RNR | Disabled |
| ROI first (node setting) | Enabled |

The wrapper allocates an `Eigen::MatrixXf` with N rows and four columns, fills XYZ and sets the fourth column (intensity) to zero. It calls `estimateGround`, obtains `getNonground()` and converts the resulting XYZ rows back into a PCL cloud. The node rejects enabling RNR because the current representation lacks real intensity.

Patchwork++ estimates ground locally rather than fitting a single global plane. ROI-first mode reduces the number of points supplied to the estimator but also removes surrounding spatial context. Full-cloud mode preserves more context at additional computational cost. The two modes should be evaluated experimentally, not assumed equivalent.

The wrapper owns one `patchwork::PatchWorkpp` through `std::unique_ptr`. The header forward-declares the external class and the destructor is defined in the implementation file, where the complete type is available. The node creates the wrapper only when Patchwork++ is selected and reuses it across callbacks, preserving any internal adaptive state. Restarting the node creates a new estimator.

A null input returns `nullptr`; an empty input returns an empty cloud without invoking the estimator. The wrapper does not independently verify ground-label accuracy or that every input point is represented in the returned non-ground output. Range filtering and ground classification can both affect output counts.

## 8. Euclidean clustering

`extractClusters` constructs a `pcl::search::KdTree<Point>` over the obstacle cloud and supplies it to `pcl::EuclideanClusterExtraction<Point>`.

| Setting | Value |
|---|---:|
| Neighbor distance tolerance | 0.08 m |
| Minimum cluster size | 5 points |
| Maximum cluster size | 5000 points |

A k-d tree accelerates spatial neighbor queries. Euclidean clustering groups connected points through successive neighborhood searches. The 8 cm tolerance is a neighbor-link distance, not a maximum cluster diameter: a chain of nearby points can connect objects farther apart than 8 cm.

A small tolerance can fragment a sparse cone; a large tolerance can merge cones with nearby obstacles or ground residues. Minimum and maximum point counts reject very small and very large connected components. The function returns an empty vector for an empty input.

## 9. Geometric cone candidate classification

`detectCones` copies the points of each cluster, obtains its coordinate extrema using `pcl::getMinMax3D`, and calculates the dimensions of an axis-aligned bounding box:

- Width = maximum X minus minimum X.
- Depth = maximum Y minus minimum Y.
- Height = maximum Z minus minimum Z.

A cluster is accepted when all of the following conditions hold:

```cpp
cone.height >= 0.10f &&
cone.height <= 0.60f &&
cone.width  <= 0.45f &&
cone.depth  <= 0.45f
```

These are empirical geometric filters, not a fitted cone model. `point_count` is stored for inspection but is not an additional classifier condition; point-count filtering occurs during clustering. No minimum width, minimum depth, verticality ratio, color or confidence score is enforced.

For accepted clusters, `pcl::compute3DCentroid` calculates the arithmetic mean of the observed points:

`centroid = (sum(x)/N, sum(y)/N, sum(z)/N)`

The centroid is not necessarily the physical cone base center. Occlusion, viewing angle, uneven sampling and ground removal can bias it. Horizontal ground fragments may satisfy the geometric limits, while fragmented real cones may fail them. The detector therefore reports candidates rather than verified cones.

## 10. ROS 2 orchestration

`LidarNode` is responsible for integration, not for implementing the individual geometric algorithms. Its constructor reads parameters, validates the ground method, optionally creates the Patchwork++ wrapper and establishes communication endpoints. `rclcpp::spin` dispatches incoming messages to `cloudCallback`.

| Topic | Direction | Payload | QoS |
|---|---|---|---|
| `artificialLIDAR` (remappable) | Input | Raw XYZ cloud | SensorDataQoS / Best Effort |
| `lidar_obstacles` | Output | Non-ground ROI cloud | Reliable, depth 10 |
| `detected_cones` | Output | One XYZ point per accepted centroid | Reliable, depth 10 |

The launch file remaps the input to `/framingLIDAR` by default. A Best Effort subscriber can match both Reliable and Best Effort publishers; this does not guarantee delivery of every message.

`publishCloud` converts PCL to `PointCloud2` and copies the original input header, preserving its timestamp and frame ID. Candidate dimensions and point counts remain internal; they are not serialized in the centroid cloud. The output contains no object IDs or color labels.

The segmentation branch catches standard exceptions and treats null output as failure. On failure the node logs a warning and publishes two empty clouds to avoid leaving old detections visible. A successful frame with no obstacles or candidates can also produce empty output, so downstream consumers cannot distinguish these situations from the cloud alone. A dedicated status interface is future work. Exceptions outside the segmentation branch can propagate to the top-level handler, which logs a fatal error and exits.

### Startup configuration

```bash
ros2 launch lidar_perception perception.launch.py ground_method:=mlesac

ros2 launch lidar_perception perception.launch.py \
    ground_method:=patchwork roi_first:=true th_dist:=0.03
```

The node reads configuration during construction. Restart it to change the effective algorithm or its settings; changing the ROS parameter store alone does not reconfigure the estimator. The current build links Patchwork++ even when MLESAC is selected at runtime.

## 11. Timing and visualization

The callback uses `std::chrono::steady_clock`. `Ground` measures the selected segmentation branch, including wrapper conversions and, in full-cloud Patchwork++ mode, the post-segmentation ROI. It excludes the initial ROI calculation. `Total` measures callback work from entry through output publication calls, excluding the final log itself. It does not measure acquisition-to-consumer latency or RViz rendering time.

Offline experiments may time `estimateGround()` alone, so compare timing scopes before comparing numbers. A reciprocal processing time is a theoretical compute rate, not measured ROS throughput. The sequential mock nominally supplies 0.5 Hz; observed gaps in the ROS tests mean not every publication was necessarily processed or observed.

In RViz, raw LiDAR provides spatial context, red points represent remaining obstacles and green markers represent candidate centroids. Disable the raw cloud to inspect segmentation and candidate positions. Green is a visualization choice, not a measured cone color. A fixed-frame warning may appear without TF data even when clouds sharing `lidar_frame` are displayed; vehicle-frame integration still requires proper transforms.

## 12. Extending the implementation

Keep geometric functions independent of ROS where practical so they can be tested with recorded clouds. When changing a threshold, preserve the baseline and compare both algorithms on identical inputs. Do not tune only for the number of detected candidates: more candidates may mean more false positives.

Recommended extension points are the ROI and clustering settings in `pipeline.cpp`, the ground adapter in `patchwork_ground.cpp`, and the ROS interface in `lidar_node.cpp`. Parameterizing the hard-coded geometric thresholds, retaining real intensity, introducing a richer detection message and validating sensor transforms are separate future tasks.

Before deployment, validate against annotated ground truth, test the physical LiDAR and benchmark sustained processing and delivery on the target computer. The existing prototype does not establish detection precision, recall or vehicle-level real-time safety.

## 13. Source basis

This document describes the supplied project snapshots of `pipeline.hpp`, `pipeline.cpp`, `patchwork_ground.hpp`, `patchwork_ground.cpp`, `lidar_node.cpp`, the mock scripts and launch configuration. It describes the implementation rather than the earlier Python pipeline or the untested external C++ translation. No new build or hardware test was performed while writing this document.
