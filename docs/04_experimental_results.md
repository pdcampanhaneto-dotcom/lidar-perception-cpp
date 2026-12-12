# 04 — Experimental Results

[Environment setup](01_environment_setup.md) | [Pipeline architecture](02_pipeline_architecture.md) | [Ground segmentation](03_ground_segmentation.md)

## 1. Purpose and scope

This report records the experimental evaluation of the preliminary C++ LiDAR-only cone candidate detection pipeline developed for UNICAMP E-Racing Driverless. It compares MLESAC and Patchwork++ in terms of processing time, output geometry, candidate counts and sensitivity to estimator state. It also records the ROS 2 integration test.

The experiments are exploratory. There are no manually annotated ground/non-ground labels or physical cone positions. A successful execution means that the program completed, not that every cone was correctly detected. Neither algorithm is treated as ground truth.

## 2. Experimental environment and data

- Ubuntu 24.04 LTS, ROS 2 Jazzy, GCC 13.3, CMake 3.28.3, PCL 1.14.
- Patchwork++ v1.4.1, commit `3e6903a1d5537a4cc2ace897b0bbb98a92d6014c`.
- Release builds; measurements on the development computer, not the target embedded platform.
- 38 recorded XYZ point clouds, converted from NumPy to ASCII PCD for offline experiments. No real intensity channel is available; RNR is disabled.
- Common ROI: x in [-1.5, 1.5] m, y in [1.2, 7.0] m, z in [-10, 10] m.
- Common downstream Euclidean clustering and geometric candidate classifier. Clustering tolerance: 0.08 m; cluster size: 5–5000 points. Candidate height: 0.10–0.60 m; width and depth at most 0.45 m.

The same recordings are reused across configurations. Repetitions measure runtime variability, not independent scenes. Dataset diversity, chronological ordering and representativeness of competition conditions have not been established.

## 3. Baseline offline pipeline

The initial standalone MLESAC pipeline processed all 38 recordings. The previously recorded baseline results were:

| Metric | Result |
|---|---:|
| Successful executions | 38/38 |
| Mean | 10.78 ms |
| Median | 9.74 ms |
| Minimum | 8.12 ms |
| Maximum | 24.49 ms |
| Candidate count range | 4–9 |
| Reciprocal of mean time | 92.75 Hz |

Source: [baseline benchmark](results/benchmark_mlesac_offline.csv). The reciprocal is a theoretical compute rate, not a measured ROS 2 throughput. This earlier benchmark is distinct from the subsequent controlled comparison; do not combine their timing samples.

## 4. Controlled ground segmentation comparison

### 4.1 Methodology

`benchmark_ground.cpp` evaluates five configurations on each of the 38 clouds, with ten measured repetitions per configuration (380 rows per method). The experiment uses a warm-up and rotates configuration order to reduce systematic ordering effects. Patchwork++ is constructed afresh for each measured execution, outside the timed pipeline. The input PCD is loaded and cleaned before the timed pipeline. The same clustering and classification code is used for all configurations.

| CSV method | Ground method | Processing order | Distance threshold |
|---|---|---|---:|
| MLESAC | MLESAC | ROI first | 0.03 m |
| PW_002 | Patchwork++ | Full cloud first | 0.02 m |
| PW_003 | Patchwork++ | Full cloud first | 0.03 m |
| PW_005 | Patchwork++ | Full cloud first | 0.05 m |
| PW_003_ROI | Patchwork++ | ROI first | 0.03 m |

Patchwork++ uses initial sensor height 0.716 m, minimum range 0.5 m, maximum range 20 m and RNR disabled. Its distance threshold is not mathematically identical to the MLESAC inlier threshold.

All 1,900 recorded executions have status `OK`. This is execution reliability for the tested dataset only.

### 4.2 Timing results

All values in milliseconds. Standard deviation is the sample standard deviation; P95 is the empirical 95th percentile with linear interpolation. Statistics were recalculated from the archived CSV.

| Method | Mean | Median | Std. dev. | P95 | Max | Mean segmentation |
|---|---:|---:|---:|---:|---:|---:|
| MLESAC | 9.24 | 8.52 | 2.68 | 17.38 | 23.59 | 3.79 |
| PW_002 | 27.45 | 25.82 | 6.26 | 36.98 | 74.21 | 20.23 |
| PW_003 | 26.20 | 24.81 | 5.55 | 34.49 | 68.10 | 20.12 |
| PW_005 | 25.26 | 23.74 | 5.63 | 33.64 | 64.25 | 20.19 |
| PW_003_ROI | 7.44 | 6.68 | 2.62 | 16.23 | 19.64 | 2.75 |

ROI-first Patchwork++ reduces mean pipeline time by 19.45% relative to MLESAC in this experiment. Full-cloud Patchwork++ at 3 cm takes approximately 2.84 times the baseline mean. The ROI-first variant is therefore an attractive experimental configuration, but cropping can remove spatial context needed by local ground estimation.

The segmentation timers are not identical: the MLESAC timer includes extracting non-ground points, while the Patchwork++ timer measures `estimateGround()` and excludes PCL/Eigen conversions. Pipeline timing is the more useful end-to-end offline comparison, although it excludes disk loading, ROS 2 communication and estimator construction.

### 4.3 Output statistics

| Method | Mean obstacle points | Mean candidates | Mean residual points |
|---|---:|---:|---:|
| MLESAC | 1525.61 | 6.08 | 920.61 |
| PW_002 | 1462.84 | 6.68 | 744.79 |
| PW_003 | 975.95 | 7.21 | 303.55 |
| PW_005 | 613.24 | 6.47 | 88.74 |
| PW_003_ROI | 967.84 | 7.39 | 292.61 |

Residual points are obstacle points not included in accepted candidate clusters. They are not necessarily ground or false positives. Likewise, higher candidate counts do not imply better recall, and fewer obstacle points do not imply more accurate ground segmentation.

The 3 cm threshold offers a preliminary compromise between retaining candidate geometry and reducing residual points. The 5 cm configuration removes more points but may also remove cone bases. This hypothesis requires point-level annotation.

## 5. Single-cloud inspection

The initial visual comparison used `conesPC20.pcd` (140,834 input points; 29,057 ROI points). Patchwork++ processed the full cloud before ROI filtering in this experiment.

| Method | Obstacles | Clusters | Candidates | Points in candidates | Residual points |
|---|---:|---:|---:|---:|---:|
| MLESAC | 1624 | 13 | 9 | 1519 | 105 |
| Patchwork++ 2 cm | 1704 | 10 | 9 | 1675 | 29 |
| Patchwork++ 3 cm | 1546 | 9 | 9 | 1543 | 3 |
| Patchwork++ 5 cm | 1309 | 9 | 9 | 1306 | 3 |

All configurations returned nine candidates, but their point memberships differed. The 5 cm configuration retained about 14.0% fewer candidate points than MLESAC and generally produced shorter candidate heights. At 3 cm, corresponding centroid differences relative to MLESAC were small in this scene (approximately 2.4 mm maximum horizontal and 7.1 mm maximum vertical difference). These are inter-method differences, not localization errors against physical cones.

## 6. Temporal-state experiment

`benchmark_temporal.cpp` compares MLESAC, a persistent Patchwork++ estimator and a reset estimator. Both Patchwork++ configurations use ROI-first processing and the 3 cm threshold. Each method has 380 recorded rows across 38 distinct clouds. All 1,140 rows have status `OK`.

| Method | Mean (ms) | Median (ms) | Std. dev. (ms) | P95 (ms) | Max (ms) |
|---|---:|---:|---:|---:|---:|
| MLESAC | 8.53 | 8.07 | 2.52 | 15.98 | 32.68 |
| PW_PERSISTENT | 7.80 | 5.80 | 8.04 | 20.25 | 48.30 |
| PW_RESET | 6.59 | 5.92 | 2.37 | 14.77 | 19.55 |

| Method | Mean obstacles | Mean candidates | Mean residual points |
|---|---:|---:|---:|
| MLESAC | 1525.61 | 6.08 | 920.61 |
| PW_PERSISTENT | 1351.19 | 7.24 | 698.51 |
| PW_RESET | 967.84 | 7.39 | 292.61 |

The persistent estimator has a lower median but a higher mean, dispersion and upper-tail latency than the reset estimator. It retains approximately 39.6% more obstacle points on average. These differences motivate investigation of adaptive state and the interaction with cropped input geometry. They do not establish that persistence is intrinsically inferior: the replay order and repeated recordings are not verified chronological vehicle motion.

## 7. Qualitative candidate association

`validate_candidates.cpp` compares MLESAC and ROI-first Patchwork++ at 3 cm using one-to-one greedy matching of candidate centroids in XY, with a maximum association distance of 0.15 m. Actual cluster points are visualized for manual inspection. The gate is an experimental association criterion, not a detection accuracy tolerance validated for the vehicle.

| Scene | MLESAC | Patchwork++ | Associated | MLESAC only | Patchwork++ only |
|---|---:|---:|---:|---:|---:|
| conesPC20 | 9 | 9 | 9 | 0 | 0 |
| conesPC210 | 6 | 8 | 6 | 0 | 2 |
| conesPC238 | 4 | 6 | 4 | 0 | 2 |
| conesPC285 | 8 | 7 | 6 | 2 | 1 |
| Total | 27 | 30 | 25 | 2 | 5 |

Manual visual observations:

- PC210: one Patchwork++-exclusive candidate appears cone-like with residual points near its base; another appears to be a horizontal fragment.
- PC238: one compact vertical Patchwork++-exclusive candidate appears cone-like; another appears to be a scattered horizontal fragment.
- PC285: one compact vertical Patchwork++-exclusive candidate appears cone-like; two MLESAC-exclusive candidates appear to be horizontal fragments near the ROI boundary.

In these four selected scenes, three Patchwork++-exclusive candidates appear to be plausible cones and two appear to be false positives; both MLESAC-exclusive candidates appear to be false positives. These are subjective observations, not verified labels. Associated candidates may also be false positives, and cones missed by both methods are unknown. No precision, recall or F1 score can be calculated from this inspection.

A simple verticality cutoff was not introduced: the plausible PC210 candidate with base residues illustrates why such a rule may reject real cones.

## 8. ROS 2 integration experiment

The final launch test used:

```bash
ros2 launch lidar_perception perception.launch.py \
    ground_method:=patchwork roi_first:=true th_dist:=0.03
```

The sequential mock replays the 38 NumPy clouds at a nominal period of 2 seconds (0.5 Hz), with Reliable publication. The perception subscriber uses `SensorDataQoS` (Best Effort), and output publishers use Reliable QoS. RViz displays raw points, non-ground points and candidate centroids. The node retains a single Patchwork++ instance between callbacks.

### 8.1 Processing time

The recorded launch log contained 390 successful processing summaries. Previously extracted descriptive statistics are:

| Metric | Ground stage | Total callback |
|---|---:|---:|
| Minimum | 2.26 ms | 6.90 ms |
| Mean | 3.57 ms | 13.89 ms |
| Median | 2.99 ms | 11.18 ms |
| Maximum | 11.31 ms | 68.59 ms |

The callback timer includes ROS/PCL conversion, filtering, segmentation, clustering, classification and publication calls, but not complete transport or display latency. The ground timer includes wrapper conversions, unlike the isolated offline Patchwork++ timer. A reciprocal mean callback time of about 72 Hz is a theoretical compute rate only.

### 8.2 Communication observations

| Metric | Observation |
|---|---:|
| Nominal input frequency | 0.500 Hz |
| Observed input frequency | 0.463 Hz |
| Observed output frequency | 0.466 Hz |
| Mock publication log entries | 429 |
| Successful processing log entries | 390 |
| Ratio of processing to publication log entries | 90.91% |

The frequency estimates come from independent observation windows and must not be divided to estimate delivery reliability. The log counts differ by 39 entries; without unique message identifiers and synchronized tracing, this cannot be interpreted as a proven DDS packet-loss count. Approximately four-second gaps were observed. The cause remains unresolved. Callback times are much shorter than the nominal two-second period, so the data do not demonstrate computational saturation at this replay rate.

### 8.3 Segmentation anomaly

Repeated frames corresponding to `conesPC20.npy` and `conesPC2_0.npy` produced approximately 9,207 obstacle points and six candidates in the persistent ROI-first ROS 2 test, with callback times around 50–69 ms. This differs substantially from the earlier single-frame comparison. Estimator state and loss of spatial context are possible explanations, not confirmed causes. Investigate using identical inputs, controlled reset/persistent state and per-sector diagnostics.

## 9. Reproduction and archived data

Build the experiments as described in [Environment Setup](01_environment_setup.md). From the workspace root:

```bash
cd tutorial_pcl/patchwork_experiment
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
./build/compare_ground ../../data/cones/conesPC20.pcd 0.03
./build/benchmark_ground ../../data/cones 10
./build/validate_candidates ../../data/cones/conesPC210.pcd
```

The temporal experiment is available as `benchmark_temporal`; consult its `main()` for the exact command-line arguments before running it. Benchmark outputs are generated in the working directory; do not run them over the archived copies.

| Archive | Contents |
|---|---|
| [benchmark_mlesac_offline.csv](results/benchmark_mlesac_offline.csv) | Earlier standalone baseline |
| [benchmark_ground.csv](results/benchmark_ground.csv) | 1,900 controlled comparison rows |
| [benchmark_ground_centroids.csv](results/benchmark_ground_centroids.csv) | Candidate coordinates and dimensions |
| [benchmark_temporal.csv](results/benchmark_temporal.csv) | 1,140 temporal comparison rows |
| [benchmark_temporal_centroids.csv](results/benchmark_temporal_centroids.csv) | Temporal candidate coordinates and dimensions |

Example statistical reproduction from the workspace root, using Python with pandas installed:

```python
import pandas as pd

for name in ('benchmark_ground.csv', 'benchmark_temporal.csv'):
    df = pd.read_csv('docs/results/' + name)
    print(name, df['status'].value_counts())
    ok = df[df['status'] == 'OK']
    print(ok.groupby('method')['pipeline_ms'].agg(
        ['count', 'mean', 'median', 'std', 'max']))
    print(ok.groupby('method')['pipeline_ms'].quantile(0.95))
    print(ok.groupby('method')[
        ['segmentation_ms', 'obstacle_points', 'cones', 'residual_points']
    ].mean())
```

## 10. Conclusions and next validation steps

The two comparative benchmarks contain 3,040 successful execution records. The 3 cm ROI-first Patchwork++ configuration is promising for computational efficiency and qualitative candidate recovery, but the persistent-state experiment and ROS 2 replay expose variability that requires further investigation. MLESAC remains the default; Patchwork++ remains an experimental alternative.

Before vehicle deployment, annotate ground and cone labels, measure detection precision/recall and localization error, verify sensor calibration, evaluate chronological sequences and different track surfaces, investigate message gaps with sequence-aware tracing, and benchmark on the actual embedded platform at the physical LiDAR publication rate. Neither the offline benchmarks nor the current ROS 2 replay certify vehicle readiness.
