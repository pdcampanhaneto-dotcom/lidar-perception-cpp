# 06 — Limitations and Future Work

**Project:** UNICAMP E-Racing Driverless — LiDAR Perception C++
**Target release:** v0.4.0
**Author:** Pedro Campanha Neto

## 1. Current status

The project implements an experimental LiDAR-only cone candidate detection pipeline using C++20, PCL and ROS 2 Jazzy. It supports recorded XYZ point clouds, ROI filtering, MLESAC or Patchwork++ ground segmentation, Euclidean clustering, geometric classification, centroid publication and RViz2 visualization.

MLESAC remains the default segmenter. Patchwork++ v1.4.1 is an experimental alternative, with ROI-first processing and a 0.03 m distance threshold as its initial configuration. Neither method has been validated for autonomous vehicle operation.

The purpose of this document is to distinguish completed implementation work from outstanding validation and to provide a proposed roadmap for future team members. Priorities are recommendations, not approved competition requirements.

## 2. Known limitations

| Area | Current limitation | Consequence |
|---|---|---|
| Dataset | 38 recorded XYZ clouds; no annotated ground truth | Accuracy and generalization cannot be established |
| Ground segmentation | Parameters tuned on a limited dataset | Ground residues and removal of cone points are possible |
| Classification | Fixed geometric thresholds | False positives and missed cones remain possible |
| Localization | Centroid of visible cluster points | May differ from the physical cone base position |
| Temporal behavior | Persistent Patchwork++ state depends on previous inputs | Results may change with sequence order and restarts |
| Communication | Incomplete correspondence between publication and processing logs | End-to-end delivery reliability is not established |
| Hardware | No physical LiDAR or target Jetson validation | Vehicle throughput and compatibility remain unknown |
| Sensor fusion | No camera association, cone color or cylindrical restoration | Not equivalent to the complete Driverless perception system |
| Build | External Patchwork++ libraries required even for MLESAC | Additional installation and maintenance burden |
| Configuration | Most geometric thresholds are hardcoded; startup-only segmenter settings | Limited runtime adaptability |

## 3. Dataset and detection accuracy

The current dataset is useful for regression testing, but successful execution and candidate counts do not establish detection accuracy. Repeated processing of the same 38 clouds does not create independent scenes.

### Recommended annotation procedure

1. Assign each cloud a stable frame identifier and preserve the original sensor coordinate system.
2. Annotate visible cones with a consistent reference position, preferably the base center if it can be estimated reliably.
3. Record uncertain, partially occluded and out-of-ROI objects separately.
4. Define which cones are eligible for evaluation before running the detector.
5. Separate parameter-tuning scenes from held-out evaluation scenes; split by recording session when additional data becomes available.
6. Associate predictions and annotations one-to-one using a documented distance gate. A minimum-cost assignment with explicit unmatched objects is preferable to an unrestricted nearest-neighbor comparison.

For matched predictions, calculate horizontal localization error and, where appropriate, vertical error. Report the mean, median and upper percentiles, together with the number of matches.

Detection metrics:

- Precision = TP / (TP + FP).
- Recall = TP / (TP + FN).
- F1 = 2 × precision × recall / (precision + recall).

Report undefined metrics explicitly when a denominator is zero. The association gate must be justified by vehicle planning requirements and annotation uncertainty. The 0.15 m gate used in exploratory candidate comparison is not an approved accuracy requirement.

If ground segmentation itself is to be evaluated, annotate ground/non-ground points or suitable representative regions and report segmentation metrics separately from cone detection metrics.

## 4. Ground segmentation investigations

### 4.1 MLESAC

The baseline fits a single approximately horizontal plane within the ROI. It is computationally efficient on the tested data, but a single plane may be inadequate for uneven ground, ramps or local changes in slope. Ground residues can become geometric false positives.

Investigate sensitivity to the plane distance threshold, angular tolerance, iteration limit and ROI boundaries. Retain the existing baseline as a reproducible reference when introducing changes.

### 4.2 Patchwork++

The alternative estimates ground locally using spatial regions and adaptive criteria. The experiments suggest that ROI-first processing can reduce computation substantially relative to full-cloud-first processing. This does not establish superior segmentation accuracy.

The current configuration uses:

| Parameter | Initial value |
|---|---:|
| sensor_height | 0.716 m |
| th_dist | 0.03 m |
| min_range | 0.5 m |
| max_range | 20.0 m |
| enable_rnr | false |
| roi_first | true |

The sensor height is an experimental estimate, not a verified vehicle calibration. RNR is disabled because real intensity values are unavailable; the wrapper supplies a zero-valued fourth column to the algorithm. Do not enable RNR using fabricated intensity.

Investigate ROI-first versus full-cloud-first with annotated data. Cropping can reduce local ground support and change the behavior of spatial regions. Evaluate thresholds jointly with cone preservation and false positives, rather than selecting the configuration with the fewest remaining points.

### 4.3 Persistent estimator anomaly

During the sequential ROS 2 experiment, some repeated clouds, including `conesPC20.npy` and `conesPC2_0.npy`, produced approximately 9,207 obstacle points and six candidates. This differs substantially from earlier isolated experiments on the same or corresponding clouds. Processing times also increased on these frames.

The cause has not been established. ROI geometry, adaptive state and sequence ordering are hypotheses, not confirmed explanations.

Recommended diagnostic experiment:

- Replay the same cloud with a newly constructed estimator and with a persistent estimator.
- Compare ROI-first and full-cloud-first while keeping other settings fixed.
- Replay the preceding sequence and record frame identifiers, ground/non-ground counts, candidate positions and timing.
- Repeat with verified chronological order, if acquisition metadata is available, and compare behavior across loop boundaries.
- Inspect the ground and non-ground clouds visually and against annotations.

Do not introduce an automatic reset policy until its effect on accuracy and stability has been measured.

## 5. Clustering, classification and localization

The current Euclidean clustering tolerance is 0.08 m, with cluster sizes between 5 and 5,000 points. Candidate classification uses axis-aligned dimensions: height from 0.10 to 0.60 m, width and depth at most 0.45 m.

These thresholds are preliminary. Point density changes with range, incidence angle, occlusion and sensor configuration. A fixed tolerance may split distant cones or merge nearby objects. Axis-aligned dimensions can also change with orientation and ground contamination.

Possible improvements include range-dependent clustering, shape descriptors, local ground-relative height, cone model fitting and cylindrical restoration. Evaluate each change independently against the baseline. A simple verticality threshold should not be adopted without validation: visual inspection found a probable cone with substantial ground residue and a low height-to-horizontal-extent ratio.

The current centroid is the mean position of observed cluster points. For planning, investigate estimation of the cone base center and its uncertainty. Do not silently change the semantic meaning of the published position; coordinate the interface with downstream consumers.

## 6. ROS 2 communication and diagnostics

The final node subscribes using `rclcpp::SensorDataQoS()` (Best Effort) and publishes obstacle and centroid clouds using Reliable QoS with depth 10. The sequential mock offers Reliable QoS; this is compatible with a Best Effort subscriber, but does not guarantee reliable delivery to that subscriber.

In the observed long sequential test, 429 mock publication records and 390 processing records were counted. The ratio is approximately 90.9%. The nominal input frequency was 0.5 Hz; observed input and output frequencies were approximately 0.463 and 0.466 Hz in separate measurement windows. These figures are diagnostic observations, not a measured DDS packet-loss rate.

Recommended instrumentation:

1. Record a unique frame identifier or use a verified unique timestamp to correlate publisher and subscriber events. ROS 2 Header does not contain a sequence number.
2. Count received callbacks, successful segmentations, segmentation failures and output publications separately.
3. Record input age and callback duration using appropriate clocks; do not subtract unrelated clock domains.
4. Compare Best Effort and Reliable configurations with controlled queue depths, publisher rates and RViz enabled/disabled.
5. Inspect topic endpoint QoS with `ros2 topic info -v`, and monitor CPU, memory and transport behavior.
6. Repeat tests at realistic sensor rates and under competing system workloads.

A failed segmentation currently produces empty output clouds. Downstream components cannot distinguish this from a valid empty scene using those clouds alone. Add explicit diagnostics or a status interface and agree on stale-data handling with planning and control before vehicle integration.

## 7. Performance and embedded deployment

Offline benchmarks demonstrate promising processing times on the development machine, but reciprocal mean processing time is only a theoretical rate. It is not measured sustained throughput or end-to-end latency.

The long ROS 2 Patchwork++ experiment recorded a mean callback processing time of approximately 13.89 ms and a maximum of 68.59 ms. These measurements exclude time before callback entry and do not establish a deadline guarantee. Offline ground segmentation timing also differs from the ROS wrapper timing; compare equivalent measurement boundaries.

On the target Jetson, measure:

- End-to-end latency and callback duration (median, p95, p99 and maximum).
- Received and processed frame rates, missing frames and queue behavior.
- CPU utilization, memory usage, temperature and power mode.
- Performance during simultaneous operation of camera, localization, planning and control.

Profile before optimizing. Candidate improvements include reducing unnecessary point cloud copies, reusing allocations, avoiding redundant ROI filtering, limiting visualization and logging overhead, and tuning clustering search. Verify output equivalence or quantify accuracy changes after each optimization.

Do not assume that GPU acceleration is necessary or beneficial without profiling. Establish latency and resource budgets with the Driverless team.

## 8. Physical LiDAR integration

The current mock-based prototype must be tested with the team's LeiShen CH128X1 LiDAR and its ROS 2 driver. The expected driver topic is `/ch/lslidar_point_cloud`, subject to confirmation on the actual system.

Proposed integration sequence:

1. Verify Ethernet connectivity and the driver's supported ROS 2 distribution on the target platform.
2. Confirm the actual topic, message fields, point count, frequency, timestamps and offered QoS.
3. Verify units, axis orientation, mounting height and frame identifier.
4. Establish the calibrated transform between LiDAR and vehicle frames using TF2.
5. Disable the mock and remap the perception input to the verified driver topic.
6. Record real data and evaluate segmentation and detection offline before closed-loop use.
7. Test stationary and controlled moving scenarios with appropriate team safety procedures.

The prototype preserves input headers but does not transform coordinates. A shared `lidar_frame` is sufficient for mock visualization, not for a complete vehicle frame tree. Motion distortion, synchronization and mounting changes must be investigated with real data.

The current PCL representation is XYZ-only. Supporting real intensity requires preserving that field through conversion and updating the Patchwork++ wrapper before evaluating RNR.

## 9. Camera fusion and downstream interfaces

The project intentionally excludes camera fusion. Future integration should build on the team's existing camera-assisted perception approach, where camera detections provide position and color information for association with LiDAR points or candidates.

Before implementing fusion, define coordinate frames, extrinsic calibration, timestamp synchronization, association gates, confidence handling and behavior when either sensor is unavailable. Evaluate ambiguous associations and occlusions. Preserve a LiDAR-only baseline to isolate the effect of fusion.

The `/detected_cones` topic currently contains XYZ centroids, not semantic cone objects. A future interface may require color, confidence, covariance, timestamp, frame and detection status. Agree on its schema with the downstream team rather than assuming that a particular custom message already exists.

## 10. Maintainability and reproducibility

- Keep the Patchwork++ revision pinned (`3e6903a1d5537a4cc2ace897b0bbb98a92d6014c`, v1.4.1).
- Validate installation on a clean machine and on the target platform; do not assume Ubuntu 24.04/Jazzy matches the vehicle environment.
- Consider an optional Patchwork++ build configuration so the baseline can compile without the external library.
- Move ROI, clustering, classification and QoS settings into documented configuration files or startup parameters.
- If dynamic parameters are introduced, implement validation and safe estimator reconfiguration; current declared parameters are read at startup.
- Add unit tests for ROI boundaries, invalid and empty clouds, cluster classification, centroid computation and parameter validation.
- Add regression tests with small redistributable fixtures and expected outputs; retain the larger dataset outside Git.
- Archive benchmark CSVs with configuration, dataset identity, software revision and hardware metadata. Keep generated logs and build products separate.
- Review package metadata and licensing with the team before broader distribution.

## 11. Proposed roadmap and acceptance evidence

| Priority | Task | Evidence of completion |
|---|---|---|
| P0 | Annotate representative scenes | Reviewed labels and documented evaluation protocol |
| P0 | Investigate persistent segmentation anomaly | Reproducible test and measured explanation or documented mitigation |
| P0 | Instrument ROS 2 delivery and failures | Correlated frame records and explicit status handling |
| P0 | Confirm sensor frames and calibration | Verified physical sensor data and calibrated transforms |
| P1 | Compare segmenters and tune parameters | Held-out precision, recall, localization and timing results |
| P1 | Benchmark target Jetson | Sustained rate, latency distribution and resource measurements under realistic load |
| P1 | Improve configuration and regression tests | Reproducible build and automated tests |
| P2 | Improve clustering and cone localization | Measured benefit relative to baseline |
| P2 | Integrate camera association and semantic outputs | Validated calibration, synchronization and downstream interface |

P0 denotes foundational validation and safety-related integration work; P1 denotes robustness and deployment work; P2 denotes further capability improvements. Tasks can overlap. The team must approve numerical acceptance thresholds based on sensor rate, vehicle speed, planning requirements and safety procedures.

## 12. Handover checklist

- [ ] Reproduce the build on a clean development environment.
- [ ] Reproduce the archived offline benchmarks and explain any discrepancies.
- [ ] Establish annotated evaluation data and held-out scenes.
- [ ] Resolve or characterize the persistent Patchwork++ anomaly.
- [ ] Measure end-to-end frame delivery and failure handling.
- [ ] Verify physical sensor calibration and coordinate transforms.
- [ ] Benchmark the target embedded platform under realistic load.
- [ ] Agree on downstream message semantics and stale-data handling.
- [ ] Complete controlled vehicle validation under team-approved safety procedures.

## 13. Related documentation

- [Environment setup](01_environment_setup.md)
- [Pipeline architecture](02_pipeline_architecture.md)
- [Ground segmentation](03_ground_segmentation.md)
- [Experimental results](04_experimental_results.md)
- [ROS 2 integration](05_ros2_integration.md)
- [Archived experimental data](results/)

The v0.4.0 target is a documented research prototype, not a production-ready perception subsystem. Preserve its reproducible baseline while validating subsequent changes against measured evidence.
