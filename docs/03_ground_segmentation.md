# 03 — Ground Segmentation

[Environment setup](01_environment_setup.md) · [Pipeline architecture](02_pipeline_architecture.md)

## 1. Purpose

Ground segmentation separates road-surface returns from points that may belong to cones or other objects. It is a preprocessing stage, not a cone detector. The remaining points are passed to the same Euclidean clustering and geometric classification stages regardless of the selected segmenter.

Two failure modes matter:

- **Ground under-segmentation:** ground points remain among obstacles, potentially connecting clusters or creating false candidates.
- **Ground over-segmentation:** object points are removed as ground, potentially shrinking cones below the classifier's minimum height or eliminating them entirely.

Neither minimizing the number of remaining points nor maximizing the number of cone candidates guarantees better detection.

## 2. Plane geometry

A plane is represented by

$$ax+by+cz+d=0.$$

For a point $p=(x,y,z)$, its perpendicular distance to the plane is

$$r(p)=\frac{|ax+by+cz+d|}{\sqrt{a^2+b^2+c^2}}.$$

The normal vector is $(a,b,c)$. Three non-collinear points define a plane. A ground model should have a normal approximately aligned with the vertical axis, assuming the sensor coordinate system is suitably oriented.

## 3. RANSAC and MLESAC

RANSAC (Random Sample Consensus) repeatedly samples minimal subsets, fits a model, evaluates its support and retains the best hypothesis. In its basic form, a point supports a hypothesis if its residual is below a distance threshold. For a plane, the minimal sample contains three points.

If the inlier fraction is $w$, the idealized number of independent trials needed for probability $P$ of sampling at least one all-inlier subset is

$$N=\left\lceil\frac{\log(1-P)}{\log(1-w^3)}\right\rceil.$$

This assumes independent sampling and non-degenerate samples. It is not a runtime guarantee.

MLESAC (Maximum Likelihood Estimation Sample Consensus) retains the random-hypothesis approach but scores models using a probabilistic residual model rather than only counting inliers. A conceptual mixture model is

$$p(r_i\mid\theta)=\gamma\,p_{\mathrm{in}}(r_i\mid\theta)+(1-\gamma)\,p_{\mathrm{out}}(r_i),$$

$$\theta^*=\arg\min_\theta\left[-\sum_i\log p(r_i\mid\theta)\right].$$

Here $\gamma$ is the inlier mixture weight, the inlier density is typically Gaussian-like around zero, and the outlier density is broad (often uniform). These equations describe the principle, not a line-by-line reproduction of PCL's internal implementation.

### 3.1 Implementation in this project

The implementation in `src/lidar_perception/src/pipeline.cpp` uses PCL's existing MLESAC implementation, not a new implementation of the statistical estimator from scratch.

| Setting | Value |
|---|---|
| Model | `pcl::SACMODEL_PERPENDICULAR_PLANE` |
| Method | `pcl::SAC_MLESAC` |
| Reference axis | `(0, 0, 1)` |
| Angular tolerance | 0.174533 rad (10 degrees) |
| Maximum iterations | 500 |
| Distance threshold | 0.03 m |
| Optimize coefficients | true |

The perpendicular-plane model constrains the plane normal to be approximately parallel to the reference axis. `SACSegmentation` returns the fitted coefficients and inlier indices. `ExtractIndices` with negative extraction retains the non-inlier points. The function returns a null pointer if there are too few input points or no plane inliers.

The input is cropped first: X from -1.5 to 1.5 m, Y from 1.2 to 7 m and Z from -10 to 10 m. This reduces computational cost and focuses estimation on the track region. The axis convention must be checked when integrating the physical sensor.

### 3.2 Example

For `conesPC20.pcd`, the original 140,834 points were reduced to 29,057 ROI points. One fitted plane had coefficients approximately `(0.04989, -0.03057, 0.99829, 0.71587)`. The negative extraction retained 1,624 points, with 27,433 assigned to the plane. The intercept suggests a ground level near -0.716 m at the sensor origin for that fit; it is not an independent measurement of mounting height.

### 3.3 Strengths and limitations

MLESAC is a simple baseline with few parameters and no cross-frame estimator state in our implementation. A single plane can be effective on a relatively flat track. However, a single global model within the ROI cannot represent arbitrary local slopes, curbs or multiple ground levels. Sampling cost and fit quality depend on the input distribution.

## 4. Patchwork++

Patchwork++ is a non-learning ground segmentation method proposed by Lee, Lim and Myung (2022). It extends Patchwork to address local under-segmentation and difficult terrain. Unlike the single-plane baseline, it divides the cloud into spatial regions and estimates local ground planes.

The following explanation describes the published method. The project links the upstream v1.4.1 implementation; details and defaults may differ from the original paper.

### 4.1 Concentric Zone Model (CZM)

Points are partitioned using horizontal range $r=\sqrt{x^2+y^2}$ and azimuth $\phi=\operatorname{atan2}(y,x)$. Concentric zones contain radial rings and angular sectors. The resulting bins allow local estimation while accounting for the changing density of LiDAR returns with distance. A bin with insufficient support can be difficult to classify reliably.

### 4.2 Region-wise Ground Plane Fitting (R-GPF)

Local low-height points provide initial ground seeds. For a seed set with mean $\mu$, a covariance matrix can be formed:

$$C=\frac{1}{n}\sum_{i=1}^{n}(p_i-\mu)(p_i-\mu)^T.$$

The eigenvector associated with the smallest eigenvalue is the least-variance direction and serves as the estimated plane normal. The plane passes through $\mu$. Local fitting and seed refinement allow the algorithm to represent terrain that is not globally planar.

### 4.3 Reflected Noise Removal (RNR)

RNR targets virtual returns caused by reflections. The paper combines low elevation, downward-looking geometry and low return intensity to identify likely reflected noise. Its height threshold is adapted by A-GLE. Our dataset contains XYZ only; supplying zero intensity is a compatibility measure, not a physical measurement. RNR is therefore disabled in the tested configuration.

### 4.4 Region-wise Vertical Plane Fitting (R-VPF)

Low points are not always ground. For example, a retaining wall can extend below an elevated road. R-VPF identifies and removes vertical-plane support from the local ground-fitting input before R-GPF, helping avoid fitting the wrong surface. This is not a general-purpose obstacle classifier.

### 4.5 Adaptive Ground Likelihood Estimation (A-GLE)

Local plane properties include uprightness, elevation and flatness. Instead of relying solely on fixed elevation and flatness thresholds, A-GLE updates them using statistics of previously accepted ground regions. For example, the paper expresses an elevation threshold for ring $m$ as

$$e_{\tau,m}=\operatorname{mean}(E_m)+a_m\operatorname{stdev}(E_m),$$

where $E_m$ contains accepted ground elevation observations and $a_m$ is a gain. Adaptation helps accommodate changes in terrain, but also makes results potentially dependent on estimator history.

### 4.6 Temporal Ground Revert (TGR)

Longer-term statistics may reject temporarily unusual but genuine ground. TGR revisits rejected ground candidates using properties of definite ground regions in the current scan, including ring-wise flatness statistics. It is a refinement of ground segmentation, not object tracking or a point-by-point temporal association between scans.

## 5. Integration with PCL and ROS 2

`patchwork_ground.hpp` and `patchwork_ground.cpp` encapsulate the external dependency. The wrapper owns a persistent `patchwork::PatchWorkpp` instance through `std::unique_ptr`.

1. Accept a PCL XYZ cloud.
2. Allocate an Eigen matrix with N rows and four columns.
3. Copy XYZ coordinates and set the intensity column to zero.
4. Call `estimateGround(points)`.
5. Retrieve `getNonground()` and convert its XYZ rows back to a PCL cloud.

A null input returns a null pointer; an empty input returns an empty cloud. The wrapper does not independently verify the correctness of the estimated ground labels. The ROS node preserves the incoming message header when publishing its results.

The persistent instance is important for adaptation. Restarting the node resets its history. The offline benchmark with fresh instances and the persistent ROS node are therefore different experimental conditions.

### 5.1 Tested configuration

| ROS parameter | Value |
|---|---|
| `ground_method` | `patchwork` (opt-in; default is `mlesac`) |
| `patchwork.roi_first` | true |
| `patchwork.sensor_height` | 0.716 m |
| `patchwork.th_dist` | 0.03 m |
| `patchwork.min_range` | 0.5 m |
| `patchwork.max_range` | 20.0 m |
| `patchwork.enable_rnr` | false |

The sensor height is an initial estimate informed by the fitted plane, not a calibrated hardware measurement. Range limits are radial, not the rectangular ROI limits. The Patchwork++ distance threshold controls local fitting and should not be interpreted as exactly equivalent to the MLESAC inlier threshold. Other upstream parameters retain their library defaults.

## 6. ROI ordering

```mermaid
flowchart TD
    A[XYZ cloud] --> B[ROI first]
    A --> C[Full cloud first]
    B --> D[Patchwork++ local segmentation]
    C --> E[Patchwork++ local segmentation]
    E --> F[ROI crop of non-ground points]
    D --> G[Clustering and cone classification]
    F --> G
```

ROI-first reduces the number of points entering the segmenter. Full-cloud-first preserves more spatial context for the concentric bins and adaptive statistics. Cropping changes bin support, not just runtime; the two orders need not produce the same labels. In particular, a narrow rectangular crop can leave some sectors sparsely populated. The ROI-first choice is an experimental compromise, not an upstream requirement.

## 7. Threshold investigation

The following single-frame results are from `conesPC20.pcd`, with full-cloud-first Patchwork++ and the standard ROI-first MLESAC baseline. They are reproduced in the archived benchmark data.

| Method | Threshold | Obstacle points | Clusters | Cone candidates | Points in accepted clusters | Residual points |
|---|---:|---:|---:|---:|---:|---:|
| MLESAC | 3 cm | 1624 | 13 | 9 | 1519 | 105 |
| Patchwork++ | 2 cm | 1704 | 10 | 9 | 1675 | 29 |
| Patchwork++ | 3 cm | 1546 | 9 | 9 | 1543 | 3 |
| Patchwork++ | 5 cm | 1309 | 9 | 9 | 1306 | 3 |

Residual points are obstacle points outside accepted cone clusters; they are not necessarily ground. A larger threshold may remove more ground but also more cone-base points. The 5 cm case reduced observed candidate heights in this scene. The 3 cm setting was retained as a preliminary balance, rather than a statistically proven optimum.

### 7.1 Dataset-wide evidence

The fresh-instance benchmark covered 38 clouds, five configurations and ten repetitions (1,900 successful executions). Arithmetic means from `results/benchmark_ground.csv` are:

| Configuration | Pipeline time (ms) | Segmentation time (ms) | Candidates/frame | Residual points/frame |
|---|---:|---:|---:|---:|
| MLESAC | 9.24 | 3.79 | 6.08 | 920.61 |
| PW 2 cm, full first | 27.45 | 20.23 | 6.68 | 744.79 |
| PW 3 cm, full first | 26.20 | 20.12 | 7.21 | 303.55 |
| PW 5 cm, full first | 25.26 | 20.19 | 6.47 | 88.74 |
| PW 3 cm, ROI first | 7.44 | 2.75 | 7.39 | 292.61 |

The segmentation timers differ in scope: MLESAC includes extraction, while the offline Patchwork++ timer measures `estimateGround()` without the PCL/Eigen conversions. The full pipeline timer is more useful for comparing the implemented configurations. The repetitions measure runtime variability; they are not 1,900 independent scenes.

The ROI-first 3 cm configuration was selected for integration because it offered a promising combination of runtime and candidate retention. Higher candidate counts are not evidence of higher recall without labels. Visual inspection of four scenes suggested both recovered cones and false candidates. A later persistent ROS test also showed unusually high obstacle counts for `conesPC20.npy` in some executions, so robustness remains unresolved.

## 8. Choosing a segmenter

| Criterion | MLESAC | Patchwork++ |
|---|---|---|
| Ground representation | One plane in ROI | Multiple local planes |
| State across callbacks | None in our implementation | Persistent adaptive estimator |
| Dependency | PCL | PCL, Eigen and upstream Patchwork++ |
| Flat track baseline | Simple and interpretable | Experimental alternative |
| Uneven terrain | Single-plane limitation | Designed for local variation; track validation pending |

Run the default baseline:

```bash
ros2 launch lidar_perception perception.launch.py ground_method:=mlesac
```

Run the experimental configuration:

```bash
ros2 launch lidar_perception perception.launch.py \
    ground_method:=patchwork roi_first:=true th_dist:=0.03
```

Parameters are read at node startup; restart to change the effective configuration. Both algorithms use the same downstream classifier. Patchwork++ is currently a required build dependency even when MLESAC is selected at runtime.

## 9. Validation priorities

- Annotate ground/non-ground points and physical cone positions; report ground precision/recall and cone precision/recall separately.
- Compare localization error using matched physical cones, not agreement with MLESAC as ground truth.
- Calibrate sensor height and orientation, then test slopes, rough surfaces and sparse sectors.
- Compare fresh and persistent estimators on genuinely chronological recordings; lexicographically sorted filenames and repeated loops do not establish real temporal continuity.
- Measure latency and message delivery at the actual LiDAR rate on the target embedded computer. The current 0.5 Hz mock does not establish real-time vehicle performance.
- Investigate the observed intermittent message gaps independently of segmentation quality.

MLESAC remains the default baseline. Patchwork++ is an experimental alternative, not a certified replacement.

## 10. References and source basis

- Torr, P. H. S., and Zisserman, A. (2000). *MLESAC: A New Robust Estimator with Application to Estimating Image Geometry*. Computer Vision and Image Understanding, 78(1), 138–156. General estimator background.
- Lee, S., Lim, H., and Myung, H. (2022). *Patchwork++: Fast and Robust Ground Segmentation Solving Partial Under-Segmentation Using 3D Point Cloud*. [arXiv:2207.11919](https://arxiv.org/abs/2207.11919), especially Section III. The paper's SemanticKITTI evaluation is not a direct MLESAC comparison or a racing-track validation.
- [Patchwork++ upstream repository](https://github.com/url-kaist/patchwork-plusplus), v1.4.1, commit `3e6903a1d5537a4cc2ace897b0bbb98a92d6014c`.
- Project sources: `src/lidar_perception/src/pipeline.cpp`, `src/lidar_perception/src/patchwork_ground.cpp`, `src/lidar_perception/src/lidar_node.cpp` and `tutorial_pcl/patchwork_experiment/`.
- Archived experimental results: [benchmark_ground.csv](results/benchmark_ground.csv). Further experimental analysis belongs in `04_experimental_results.md`.
