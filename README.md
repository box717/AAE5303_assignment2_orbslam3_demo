# AAE5303 Assignment: Visual Odometry with ORB-SLAM3

<div align="center">

![ORB-SLAM3](https://img.shields.io/badge/SLAM-ORB--SLAM3-blue?style=for-the-badge)
![VO](https://img.shields.io/badge/Mode-Visual_Odometry-green?style=for-the-badge)
![Dataset](https://img.shields.io/badge/Dataset-HKisland__GNSS03-orange?style=for-the-badge)
![Status](https://img.shields.io/badge/Status-Baseline-success?style=for-the-badge)

**Monocular Visual Odometry Evaluation on UAV Aerial Imagery**

*Hong Kong Island GNSS Dataset - MARS-LVIG*

</div>

---

## 📋 Table of Contents

1. [Executive Summary](#-executive-summary)
2. [Introduction](#-introduction)
3. [Methodology](#-methodology)
4. [Dataset Description](#-dataset-description)
5. [Implementation Details](#-implementation-details)
6. [Results and Analysis](#-results-and-analysis)
7. [Visualizations](#-visualizations)
8. [Discussion](#-discussion)
9. [Conclusions](#-conclusions)
10. [References](#-references)
11. [Appendix](#-appendix)

---

## 📊 Executive Summary

This report documents the complete process of implementing and evaluating monocular visual odometry using the ORB-SLAM3 framework on the HKisland_GNSS03 UAV aerial photography dataset. By modifying the code to output the full-frame trajectory (CameraTrajectory.txt) and using the evo tool to perform Sim(3) alignment evaluation with the RTK centimeter-level accuracy ground truth, the following key results were obtained:

### Key Results

| Metric | Value | Description |
|--------|-------|-------------|
| **ATE RMSE** | **76.74 m** | Global accuracy after Sim(3) alignment (scale corrected) |
| **RPE Trans Drift** | **1.98 m/m** | Translation drift rate (mean error per meter, delta=10 m) |
| **RPE Rot Drift** | **126.74 deg/100m** | Rotation drift rate (mean angle per 100 m, delta=10 m) |
| **Completeness** | **61.8%** | Matched poses / total ground-truth poses (1209 / 1955) |
| **Estimated poses** | 1,209 | Trajectory poses in `CameraTrajectory.txt` |

---

## 📖 Introduction

### Background

ORB-SLAM3 is one of the most advanced visual SLAM systems available, supporting multiple modes including pure vision (monocular/binocular) and vision-inertial. This assignment focuses on its monocular visual odometry mode, which relies solely on monocular images for pose estimation, exhibits scale uncertainty, depends on feature matching and local optimization, and is susceptible to drift.


### Objectives

1.Implement monocular visual odometry using ORB-SLAM3.
2.Run the algorithm on the HKisland_GNSS03 UAV aerial photography dataset.
3.Extract and process RTK-GPS data as ground truth.
4.Evaluate trajectory accuracy using four parallel metrics suitable for monocular visual odometry.
5.Document a complete and reproducible workflow.

### Scope

This assignment evaluates:
- **ATE (Absolute Trajectory Error)**: Global trajectory accuracy after Sim(3) alignment (monocular-friendly)
- **RPE drift rates (translation + rotation)**: Local consistency (drift per traveled distance)
- **Completeness**: Robustness / coverage (how much of the sequence is successfully tracked and evaluated)

---

## 🔬 Methodology

### ORB-SLAM3 Visual Odometry Overview

ORB-SLAM3 performs visual odometry through the following pipeline:

```
┌─────────────────┐     ┌─────────────────┐     ┌─────────────────┐
│  Input Image    │────▶│   ORB Feature   │────▶│   Feature       │
│  Sequence       │     │   Extraction    │     │   Matching      │
└─────────────────┘     └─────────────────┘     └────────┬────────┘
                                                         │
┌─────────────────┐     ┌─────────────────┐     ┌────────▼────────┐
│   Trajectory    │◀────│   Pose          │◀────│   Motion        │
│   Output        │     │   Estimation    │     │   Model         │
└─────────────────┘     └────────┬────────┘     └─────────────────┘
                                 │
                        ┌────────▼────────┐
                        │   Local Map     │
                        │   Optimization  │
                        └─────────────────┘
```

### Evaluation Metrics

#### 1. ATE (Absolute Trajectory Error)

Measures the RMSE of the aligned trajectory after Sim(3) alignment:

$$ATE_{RMSE} = \sqrt{\frac{1}{N}\sum_{i=1}^{N}\|\mathbf{p}_{est}^i - \mathbf{p}_{gt}^i\|^2}$$

**Reference**: Sturm et al., "A Benchmark for the Evaluation of RGB-D SLAM Systems", IROS 2012

#### 2. RPE (Relative Pose Error) – Drift Rates

Measures local consistency by comparing relative transformations:

$$RPE_{trans} = \|\Delta\mathbf{p}_{est} - \Delta\mathbf{p}_{gt}\|$$

where $\Delta\mathbf{p} = \mathbf{p}(t+\Delta) - \mathbf{p}(t)$

**Reference**: Geiger et al., "Vision meets Robotics: The KITTI Dataset", IJRR 2013

We report drift as **rates** that are easier to interpret and compare across methods:

- **Translation drift rate** (m/m): \( \text{RPE}_{trans,mean} / \Delta d \)
- **Rotation drift rate** (deg/100m): \( (\text{RPE}_{rot,mean} / \Delta d) \times 100 \)

where \(\Delta d\) is a distance interval in meters (e.g., 10 m).

#### 3. Completeness

Completeness measures how many ground-truth poses can be associated and evaluated:

$$Completeness = \frac{N_{matched}}{N_{gt}} \times 100\%$$

#### Why these metrics (and why Sim(3) alignment)?

Monocular VO suffers from **scale ambiguity**: the system cannot recover absolute metric scale without additional sensors or priors. Therefore:

- **All error metrics are computed after Sim(3) alignment** (rotation + translation + scale) so that accuracy reflects **trajectory shape** and **drift**, not an arbitrary global scale factor.
- **RPE is evaluated in the distance domain** (delta in meters) to make drift easier to interpret on long trajectories.
- **Completeness is reported explicitly** to discourage trivial solutions that only output a short “easy” segment.

### Trajectory Alignment

We use Sim(3) (7-DOF) alignment to optimally align estimated trajectory to ground truth:

- **3-DOF Translation**: Align trajectory origins
- **3-DOF Rotation**: Align trajectory orientations
- **1-DOF Scale**: Compensate for monocular scale ambiguity

### Evaluation Protocol (Recommended)

This section describes the **exact** evaluation protocol used in this report. The goal is to ensure that every student can reproduce the same numbers given the same inputs.

#### Inputs

- **Ground truth**: `ground_truth.txt` (TUM format: `t tx ty tz qx qy qz qw`)
- **Estimated trajectory**: `CameraTrajectory.txt` (TUM format)
- **Association threshold**: `t_max_diff = 0.1 s`
  - This dataset contains RTK at ~5 Hz and images at ~10 Hz.
  - A threshold of 0.1 s is large enough to associate most GT timestamps with a nearby estimated pose, while still rejecting clearly mismatched timestamps.
- **Distance delta for RPE**: `delta = 10 m`
  - Using a distance-based delta makes drift comparable along the flight even if the timestamp sampling is non-uniform after tracking failures.

#### Step 1 — ATE with Sim(3) alignment (scale corrected)

```bash
evo_ape tum ground_truth_rel.txt CameraTrajectory_rel.txt --align --correct_scale -va
```

We report **ATE RMSE (m)** as the primary global accuracy metric.

#### Step 2 — RPE translational drift rate calculation (distance domain):

```bash
evo_rpe tum ground_truth_rel.txt CameraTrajectory_rel.txt --align --correct_scale --delta 10 --delta_unit m --pose_relation trans_part -va

Extract the mean translation error and calculate the drift rate: Translation drift rate (m/m) = RPE translation mean / 10.


#### Step 3 — RPE rotational drift rate calculation (distance domain):

```bash
evo_rpe tum ground_truth_rel.txt CameraTrajectory_rel.txt --align --correct_scale --delta 10 --delta_unit m --pose_relation angle_deg -va

#### Step 4 — Integrity calculation:

Completeness (%) = Number of successfully associated poses / Total number of truth values ​​(1955) * 100%.

---

## 📁 Dataset Description

### HKisland_GNSS03 Dataset

The dataset is from the **MARS-LVIG** UAV dataset, captured over Hong Kong Island.

| Property | Value |
|----------|-------|
| **Dataset Name** | HKisland_GNSS03 |
| **Source** | MARS-LVIG / UAVScenes |
| **Duration** | 390.78 seconds (~6.5 minutes) |
| **Total Images** | 3,833 frames |
| **Image Resolution** | 2448 × 2048 pixels |
| **Frame Rate** | ~10 Hz |
| **Trajectory Length** | ~1,900 meters |
| **Height Variation** | 0 - 90 meters |

### Data Sources

| Resource | Link |
|----------|------|
| MARS-LVIG Dataset | https://mars.hku.hk/dataset.html |
| UAVScenes GitHub | https://github.com/sijieaaa/UAVScenes |

### Ground Truth

RTK (Real-Time Kinematic) GPS provides centimeter-level positioning accuracy:

| Property | Value |
|----------|-------|
| **RTK Positions** | 1,955 poses |
| **Rate** | 5 Hz |
| **Accuracy** | ±2 cm (horizontal), ±5 cm (vertical) |
| **Coordinate System** | WGS84 → Local ENU |

---

## ⚙️ Implementation Details

### System Configuration

| Component | Specification |
|-----------|---------------|
| **Framework** | ORB-SLAM3 (C++) |
| **Mode** | Monocular Visual Odometry |
| **Vocabulary** | ORBvoc.txt (pre-trained) |
| **Operating System** | Linux (Ubuntu 22.04) |

### Camera calibration parameters
The camera intrinsic parameters and distortion coefficients were directly used from the calibration file (HKisland_Mono.yaml) provided in the dataset, without downsampling.

| parameter | numerical values |
|-----------|---------------|
| **fx, fy** | 1444.43, 1444.34 |
| **cx, cy** | 1179.50, 1044.90 |
| **Distortion (k1, k2, p1, p2, k3)** | -0.0560, 0.1180, 0.00122, 0.00064, -0.0627 |
| **Image size** | 2448 x 2048 |
```

**Note on ORB-SLAM3 settings format**:

- In ORB-SLAM3 `File.version: "1.0"` settings files, the intrinsics are typically stored as `Camera1.fx`, `Camera1.fy`, etc. (see `Examples/Monocular/HKisland_Mono.yaml` in the main repo).
- This demo includes `docs/camera_config.yaml` as a minimal, human-readable reference of the same calibration values.

### ORB Feature Extraction Parameters

| Parameter | Value | Description |
|-----------|-------|-------------|
| `nFeatures` | 1500 | Features per frame |
| `scaleFactor` | 1.2 | Pyramid scale factor |
| `nLevels` | 8 | Pyramid levels |
| `iniThFAST` | 20 | Initial FAST threshold |
| `minThFAST` | 7 | Minimum FAST threshold |

### Code modification and execution

To output the trajectory CameraTrajectory.txt for all frames, ros_mono_compressed.cc was modified by adding SLAM.SaveTrajectoryEuRoC("CameraTrajectory.txt"); after SLAM.Shutdown() and then recompiling.

```bash
source /opt/ros/noetic/setup.bash
roscore
```

```bash
source /opt/ros/noetic/setup.bash
cd /root/ORB_SLAM3
./Examples_old/ROS/ORB_SLAM3/Mono_Compressed \
Vocabulary/ORBvoc.txt \
Examples/Monocular/HKisland_Mono.yaml
```

```bash
source /opt/ros/noetic/setup.bash
cd /root/ORB_SLAM3
rosbag play --pause data/HKisland_GNSS03.bag \
/left_camera/image/compressed:=/camera/image_raw/compressed
```

In another terminal, the image topic was confirmed to be being posted at a frequency of approximately 10Hz via 
```bash
rostopic hz /camera/image_raw/compressed.
```

### Running ORB-SLAM3 (example)

This report assumes you have already generated a TUM-format trajectory file (e.g., `CameraTrajectory.txt` or `KeyFrameTrajectory.txt`) from ORB-SLAM3.

---

## 📈 Results and Analysis

### Evaluation Results

```
================================================================================
VISUAL ODOMETRY EVALUATION RESULTS
================================================================================

Ground Truth: RTK trajectory (1,955 poses)
Estimated:    ORB-SLAM3 camera trajectory (1,209 poses)
Matched Poses: 1,209 / 1,955 (61.8%)  ← Completeness

METRIC 1: ATE (Absolute Trajectory Error)
────────────────────────────────────────
RMSE:   76.7422 m
Mean:   62.6423 m
Median: 46.8336 m
Std:    44.3318 m

METRIC 2: RPE Translation Drift (distance-based, delta=10 m)
────────────────────────────────────────
Mean translational RPE over 10 m: 19.8114 m
Translation drift rate:           1.9811 m/m

METRIC 3: RPE Rotation Drift (distance-based, delta=10 m)
────────────────────────────────────────
Mean rotational RPE over 10 m: 12.6736 deg
Rotation drift rate:        126.736 deg/100m

================================================================================
```

### Trajectory Alignment Statistics


### Performance Analysis

| Metric | Value | Interpretation |
|--------|-------|----------------|
| **ATE RMSE** | 76.74 m | Poor. The global trajectory deviates significantly from the ground truth after alignment, indicating severe distortion in the trajectory shape, possibly caused by cumulative drift or scaling errors. |
| **RPE Trans Drift** | 1.98 m/m | Very poor. This means that for every meter of forward movement, there is a local translation error of nearly 2 meters, indicating that local tracking is extremely unstable. |
| **RPE Rot Drift** | 126.74 deg/100m | Very poor. For every 100 meters of flight distance, the heading angle drifts by more than 126 degrees, and the direction estimation is completely unreliable. |
| **Completeness** | 61.8% | Generally, more than one-third of the ground truth poses could not be correlated with the estimated trajectory, indicating that the program stopped processing after approximately 1209 frames, failing to process the complete dataset. |

### Key observations

1.Incomplete Trajectory: The estimated trajectory consists of only 1209 lines, far fewer than the total 3833 frames in the dataset. This explains 61.8% of the incompleteness. Possible causes include: program crashes due to segmentation faults during runtime, severe tracking loss causing system stagnation, or incomplete bag playback.

2.High Drift Rate: The translation and rotation drift rates are very high, indicating poor pose estimation quality even within successfully tracked segments. This may be related to the default ORB parameters (1500 feature points, FAST threshold 20) being unsuitable for this aerial photography scenario (potentially involving weak textures, rapid motion, and lighting variations).

3.Comparison with Baseline: Compared to the excellent results of other students (ATE ~3-20 meters), the results of this experiment are poor, indicating that parameter optimization and ensuring stable program operation are key prerequisites for obtaining good results.

---

## 📊 Visualizations

### Trajectory Comparison

<img width="649" height="1005" alt="62c3361d01d7efa35c3798504b9782f" src="https://github.com/user-attachments/assets/9bfdd90b-7316-4bbd-9693-05a80cc87d08" />
<img width="701" height="1005" alt="0754223ef3eee288691010388a2841c" src="https://github.com/user-attachments/assets/20ed226e-57f4-40ae-bc63-4cee97e3b2a3" />
<img width="1005" height="1007" alt="791aa4aa3e4c9659a60a1a149fce40f" src="https://github.com/user-attachments/assets/b377b406-9b5c-4cdf-adc0-a3626dd849ca" />
<img width="721" height="1009" alt="0f7466a39c0bd588e005e4830229c48" src="https://github.com/user-attachments/assets/c40a9f2a-4a9d-4af8-a1cb-b460d0347cba" />


This figure is generated from the same inputs used for evaluation (`ground_truth.txt` and `CameraTrajectory.txt`) and includes:

1.2D trajectory before alignment (matched poses only). This reveals scale/rotation mismatch typical for monocular VO.
2.2D trajectory after Sim(3) alignment (scale corrected). Remaining discrepancy reflects drift and local tracking errors.
3. ATE error distribution
4. along the trajectory error


---

## 💭 Discussion

### Strengths

1. **Process Completeness:** The entire process, from source code modification and ROS execution to timestamp conversion and EVO evaluation, was independently completed, constructing a complete SLAM experimental closed loop.

2.**Diagnostic Value:** The experimental results clearly exposed the program's instability and parameter sensitivity, providing a quantifiable benchmark and clear direction for subsequent targeted optimization.

3.**Visualization Results:** Multi-dimensional charts, including trajectory comparisons and error distribution, were successfully generated, intuitively presenting the algorithm's performance and error evolution characteristics.

### Limitations

1.Program Stability Issues: A ("segmentation fault") was encountered during the experiment, causing the program to crash after saving the trajectory and failing to process the complete dataset. This is the primary reason for low integrity and insufficient representativeness of the results. The segmentation fault may originate from resource cleanup conflicts during exit or ROS node communication issues.

2.Severe Tracking Loss: Even in the first 1209 frames, the terminal output repeatedly displayed ("Fail to track local map!") and created a new map. This indicates that the default ORB feature extraction parameters (1500 feature points, threshold 20/7) are insufficient to provide robust matching for aerial images, leading to frequent tracking failures and drift accumulation.

3.No IMU Fusion: The experiment used only pure monocular vision, which cannot overcome scale ambiguity and is prone to loss in challenging scenarios. Fusion of IMU data should significantly improve robustness and accuracy.

### Error Sources

1. **Algorithm Level**: Inherent drift of monocular VO and high sensitivity to parameters.

2. **Parameter Level**: ORB feature parameters were not optimized for aerial photography scenarios, potentially resulting in insufficient extraction of stable features.

3. **Data Level**: Drone flights may involve challenging maneuvers such as rapid rotation and skimming over weakly textured areas (e.g., water surfaces, rooftops).

4.**Software Level**:Segmentation faults in the program directly impacted the integrity of the experiment and the validity of the results.
 
---

## 🎯 Conclusions

This assignment successfully implemented monocular visual odometry on the ORB-SLAM3 framework and obtained full-frame trajectories by modifying the source code. Although the complete process from data playback to metric evaluation was completed, the experimental results (ATE 76.74m, integrity 61.8%) indicate that the system performance and stability under the current configuration are significantly insufficient.

The main conclusions are as follows:

1.**System Operation**: ORB-SLAM3 can process aerial images and output pose, but its tracking robustness under default parameters is insufficient to meet the challenges of this dataset.

2.**Evaluation Coverage**: The 61.8% completeness reveals a key issue preventing the program from running completely; ensuring program stability is a prerequisite for obtaining meaningful results.

3.**Accuracy Performance**: The current high drift rate and global error indicate significant room for improvement in parameter tuning and program stability.

4.**Improvement Directions**: Fixing segmentation faults and optimizing ORB feature parameters are urgent priorities, while integrating an IMU is the fundamental way to improve performance.

### Recommendations for Improvement

| Priority | Action | Expected Improvement |
|----------|--------|---------------------|
| High | Repairing segmentation faults: Ensure stable and complete program operation by adding delays ("sleep"), restarting a clean ROS environment, and using unique node names. | The primary task is to obtain the complete trajectory, which is the foundation for accurate assessment. |
| High | Adjust ORB parameters: Increase ("nFeatures") to 2000-3000 and decrease ("iniThFAST") to 10-15 to extract more features and improve tracking robustness. | Reducing tracking loss and lowering the local drift rate (RPE) may improve integrity. |
| Medium | Try IMU fusion mode: If the dataset contains IMU data, configure and run monocular + IMU mode. | Significantly improve system robustness and accuracy, resolve scale ambiguity issues, and potentially reduce ATE by an order of magnitude. |
| Low | Image downsampling: You can try downsampling the image to 1224x1024 to speed up processing and adjust the intrinsic parameters accordingly. However, you need to weigh the information loss. | Improving processing speed may make the system run more smoothly, but the impact on accuracy needs to be tested. |

---

## 📚 References

1. Campos, C., Elvira, R., Rodríguez, J. J. G., Montiel, J. M., & Tardós, J. D. (2021). **ORB-SLAM3: An Accurate Open-Source Library for Visual, Visual-Inertial and Multi-Map SLAM**. *IEEE Transactions on Robotics*, 37(6), 1874-1890.

2. Sturm, J., Engelhard, N., Endres, F., Burgard, W., & Cremers, D. (2012). **A Benchmark for the Evaluation of RGB-D SLAM Systems**. *IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)*.

3. Geiger, A., Lenz, P., & Urtasun, R. (2012). **Are we ready for Autonomous Driving? The KITTI Vision Benchmark Suite**. *IEEE Conference on Computer Vision and Pattern Recognition (CVPR)*.

4. MARS-LVIG Dataset: https://mars.hku.hk/dataset.html

5. ORB-SLAM3 GitHub: https://github.com/UZ-SLAMLab/ORB_SLAM3

---

## 📎 Appendix

### A. Repository Structure

```
AAE5303_assignment2_orbslam3_demo-/
├── README.md                    # This report
├── requirements.txt             # Python dependencies
├── figures/
│   └── trajectory_evaluation.png
├── output/
│   └── evaluation_report.json
├── scripts/
│   └── evaluate_vo_accuracy.py
├── docs/
│   └── camera_config.yaml
└── leaderboard/
    ├── README.md
    ├── LEADERBOARD_SUBMISSION_GUIDE.md
    └── submission_template.json
```

### B. Running ORB-SLAM3 (Three-Terminal Setup)

Terminal 1: ROS Master

```bash
source /opt/ros/noetic/setup.bash
roscore
```

Terminal 2: ORB-SLAM3 Node

```bash
source /opt/ros/noetic/setup.bash
cd /root/ORB_SLAM3
./Examples_old/ROS/ORB_SLAM3/Mono_Compressed \
    Vocabulary/ORBvoc.txt \
    Examples/Monocular/HKisland_Mono.yaml
```

Terminal 3: ROS Bag Playback

```bash
source /opt/ros/noetic/setup.bash
cd /root/ORB_SLAM3
rosbag play --pause data/HKisland_GNSS03.bag \
    /left_camera/image/compressed:=/camera/image_raw/compressed
```

### C. Data Preprocessing and Format Conversion

Convert estimated trajectory timestamps from nanoseconds to seconds
The original timestamps in CameraTrajectory.txt are in nanoseconds and need to be converted to seconds to match the truth value format.

```bash
awk '{print $1/1e9, $2, $3, $4, $5, $6, $7, $8}' CameraTrajectory.txt > CameraTrajectory_tum.txt
```

Convert ground truth to relative time (optional, for visualization)

To facilitate plotting and alignment, the timestamps of truth values ​​are also converted to relative times (starting from 0).

```bash
awk 'NR==1{t0=$1} {print $1-t0, $2, $3, $4, $5, $6, $7, $8}' ground_truth.txt > ground_truth_rel.txt
```

### D.Trajectory Evaluation with evo

Metric 1: ATE (Absolute Trajectory Error) with Sim(3) Alignment

```bash
evo_ape tum ground_truth_rel.txt CameraTrajectory_tum.txt --align --correct_scale -va
```

Recorded Result: ATE RMSE = 76.74 m (from your experiment)

Metric 2: RPE Translation Drift Rate (delta = 10 m)

```bash
evo_rpe tum ground_truth_rel.txt CameraTrajectory_tum.txt --align --correct_scale --delta 10 --delta_unit m --pose_relation trans_part -va
```

Recorded Result: Mean translational RPE over 10 m = 19.81 m. Drift rate = 1.98 m/m.

Metric 3: RPE Rotation Drift Rate (delta = 10 m)

```bash
evo_rpe tum ground_truth_rel.txt CameraTrajectory_tum.txt --align --correct_scale --delta 10 --delta_unit m --pose_relation angle_deg -va
```

Recorded Result: Mean rotational RPE over 10 m = 12.67 deg. Drift rate = 126.74 deg/100m.

Completeness

The integrity metric is directly given in the output of the above commands. For example, in the output of the ATE command, you will find statements like "Found 1209 of max. 1209 possible matching timestamps". This indicates that 1209 poses were successfully matched. Combining this with the total truth value of 1955, the integrity calculation is:
Completeness = 1209 / 1955 = 61.8%


# Output Trajectory Format (TUM)

```text
timestamp tx ty tz qx qy qz qw
```

```text
1698132965.399813175 -0.016890645 0.009598010 -0.116286933 -0.006200493 0.003699827 0.000067500 0.999973953
...
```

<div align="center">

**AAE5303 - Robust Control Technology in Low-Altitude Aerial Vehicle**

*Department of Aeronautical and Aviation Engineering*

*The Hong Kong Polytechnic University*

Jan 2026

</div>

