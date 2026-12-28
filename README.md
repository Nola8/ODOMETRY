# GenZ-ICP: LiDAR Odometry Paper Replication

## Overview

This project presents a partial replication of the research paper:

**GenZ-ICP: Generalizable and Degeneracy-Robust LiDAR Odometry Using an Adaptive Weighting**

Authors: Daehan Lee, Hyungtae Lim, and Soohee Han (2024/2025, IEEE Robotics and Automation Letters)

Paper: [https://arxiv.org/abs/2411.06766](https://arxiv.org/abs/2411.06766)

Original implementation: [https://github.com/cocel-postech/genz-icp](https://github.com/cocel-postech/genz-icp)

The objective is to reproduce the performance of **GenZ-ICP** on **KITTI Odometry Sequence 00** using ROS 2 Humble and evaluate trajectory accuracy against ground truth. The repository also documents a published-results comparison with **Point-LIO** (Combination 8) and an APE-only parameter ablation study (Part 6).

---

## Experimental Environment

| Component | Configuration |
| :--- | :--- |
| Operating system | Ubuntu 22.04 (WSL2 on Windows 11) |
| ROS distribution | ROS 2 Humble |
| Algorithm | GenZ-ICP (`cocel-postech/genz-icp`) |
| Dataset | KITTI Odometry Sequence 00 |
| LiDAR frames | 4,541 |
| Evaluation toolkit | EVO (`evo_ape`, `evo_rpe`) |
| Additional evaluation | KITTI relative translational drift script (`kitti_rel_err.py`) |

GenZ-ICP upstream commit: `<COMMIT_SHA>` *(replace with output of `git -C ~/ros2_ws/src/genz-icp rev-parse HEAD`)*

---

## Methodology

Two core components were evaluated:

### Part 3: Baseline GenZ-ICP Replication
GenZ-ICP was executed using its ROS 2 Humble interface (`odometry.launch.py`) on KITTI Odometry Sequence 00 (`velodyne_points`) using the baseline configuration saved in:

`configs/genz_icp_kitti00.yaml`

### Part 6: APE-Only Parameter Ablation
To evaluate sensitivity without modifying the core algorithm, one parameter was varied relative to the baseline configuration (see `configs/part6_ape_ablation.yaml` or the offline Open3D script in `scripts/ablate_icp_kitti.py`). Both runs were scored using identical `evo_ape kitti` flags (`-va --plot_mode xz`).

For the detailed procedure and literature summaries, see [`docs/part2_genz_icp.md`](docs/part2_genz_icp.md) and [`docs/part2_point_lio.md`](docs/part2_point_lio.md).

---

## Trajectory Processing

The estimated ROS 2 trajectory was exported to KITTI pose format (`results/kitti_00/00_ros2_poses_kitti.txt`).

When comparing against KITTI ground truth (`00.txt`):
* Verify that both files have the exact same frame count (`wc -l`).
* Use **SE(3) Umeyama alignment (`-a`)** for global **APE** evaluation.
* Run **RPE without `-a`** so global trajectory alignment does not distort consecutive frame-to-frame relative poses.

---

## Results

### Local Run Metrics (KITTI Sequence 00)

| Metric | GenZ-ICP Local Run (`00_ros2_poses_kitti.txt`) | Notes |
| :--- | :--- | :--- |
| **APE RMSE (m)** | `3.7713` | Mean `3.3667 m`, Median `3.0001 m`, Std `1.6993 m`, Min `0.7131 m`, Max `7.3321 m`, SSE `64585.55` |
| **RPE RMSE (m, `delta=1`)** | `1.2164` *(with `-a`)* | Re-run without `-a` and verify line counts / frame alignment |

The baseline GenZ-ICP run achieved an **APE RMSE of 3.7713 m** over KITTI Sequence 00 without loop closure, which is well aligned with pure LiDAR odometry expectations. However, the evaluation covers only one sequence and does not constitute a full reproduction of the entire KITTI benchmark.

Detailed measurements and plots are stored in `results/kitti_00/` and `logs/evo_summary.txt`.

---

## Published Method Comparison

This project compares the published results of **GenZ-ICP** (Paper 2) and **Point-LIO** (Paper 5), alongside our local Part 3 GenZ-ICP run. GenZ-ICP adaptively weights point-to-plane and point-to-point residuals based on local geometry to handle corridor degeneracy, whereas Point-LIO is a tightly coupled, point-wise LiDAR-inertial EKF designed for high-rate motion and IMU saturation resilience.

| Dimension | GenZ-ICP (Paper 2) | Point-LIO (Paper 5) | Local Run (GenZ-ICP, Part 3) |
| :--- | :--- | :--- | :--- |
| **Sensors** | 3D LiDAR only | 3D LiDAR + IMU (tightly coupled) | 3D LiDAR only (KITTI Seq. 00) |
| **Dataset** | KITTI, Newer College, SubT-MRS, HILTI-Oxford, Ground-Challenge | Custom (`Park`, `Square`, `Corridor`, `Odo`, `Satu-1`, `Satu-2`, UAVs) & 12 public sequences | KITTI Odometry Seq. 00 (`00_ros2_poses_kitti.txt`) |
| **Error / Metric** | 0.51% relative translational error (Table III, Seq. 00–10 avg); no loop closure | 4–8 kHz (6,955 Hz avg); 0.080 m `Park` drift; 4/5 best RMSE, 5/7 lowest drift | APE RMSE `3.7713 m` (mean `3.3667 m`, max `7.3321 m`) |
| **Runtime / Rate** | Scan-rate (~10–20 Hz typical for spinning LiDAR) | Point-wise EKF: 32.94 ms (`Park`), 1.69 ms (`Odo`), 20.27 ms avg total | Evaluated offline with `evo_ape` / `evo_rpe` |
| **Hardware** | Standard CPU workstation (native Linux) | DJI Manifold 2-C7 (i7-8550U, 8 GB RAM) & Khadas VIM3 Pro (ARM, 4 GB RAM) | Windows 11 + WSL2 Ubuntu (ROS 2 Humble) |
| **Failure Cases** | Aggressive rotation deskew error; long unvisited loops | Startup angular velocity beyond IMU range; untuned long-run drift | High RPE (`1.22 m`) when run with `-a`; potential frame-index/timestamp offset |

---

## Part 6: APE-Only Parameter Change Study

An additional experiment evaluated the impact of changing a single parameter while keeping evaluation strictly scoped to translation **APE** (`evo_ape kitti -va --plot_mode xz`).

| Run / Parameter Setting | Changed Parameter | APE RMSE (m) | Mean (m) | Median (m) | Std (m) | Min (m) | Max (m) | SSE |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| Baseline (Part 3) | Default / Part 3 config | `3.7713` | `3.3667` | `3.0001` | `1.6993` | `0.7131` | `7.3321` | `64585.55` |
| Variant A (Part 6) | `<e.g., voxel_size>` | `<measure>` | `<measure>` | `<measure>` | `<measure>` | `<measure>` | `<measure>` | `<measure>` |

* Configurations: `configs/genz_icp_kitti00.yaml`, `configs/part6_ape_ablation.yaml`
* Saved plots & results: `results/part6_ape/`

---

## Visualization

* **APE Trajectory & Error Plots:** `results/kitti_00/genz_icp_00_ape.png`
* **RPE Error Plot:** `results/kitti_00/genz_icp_00_rpe.png`
* **Part 6 Ablation Plots:** `results/part6_ape/base_ape.png`, `results/part6_ape/variant_ape.png`
* **Screen Recording / Demo:** `<ADD_LINK_HERE>`

---

## Reproduction

### 1. Obtain GenZ-ICP
Clone the original implementation into your ROS 2 workspace:

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/cocel-postech/genz-icp.git
cd genz-icp
git checkout <COMMIT_SHA>
```

### 2. Build GenZ-ICP
From the workspace root:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash

colcon build \
  --packages-select genz_icp \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  --symlink-install

source install/setup.bash
```

### 3. Prepare KITTI Sequence 00
Download KITTI Odometry Sequence 00 (Velodyne point clouds and ground-truth `poses/00.txt`) from:

[https://www.cvlibs.net/datasets/kitti/](https://www.cvlibs.net/datasets/kitti/)

Raw `.bin` scans and ROS 2 bags (`.db3` / `.mcap`) are **not** included in this repository.

### 4. Link Configs and Run the Pipeline
Link this repository's tracked config files into `genz-icp` so parameters stay version-controlled:

```bash
ln -sf "$(pwd)/configs/genz_icp_kitti00.yaml" ~/ros2_ws/src/genz-icp/ros/config/genz_icp_kitti00.yaml
```

**Terminal 1: Launch GenZ-ICP**
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch genz_icp odometry.launch.py topic:=/velodyne_points config_file:=genz_icp_kitti00.yaml
```

**Terminal 2: Play the ROS 2 bag**
```bash
ros2 bag play /path/to/kitti_sequence_00_ros2_bag --clock
```

### 5. Evaluate the Trajectory
Run the evaluation script to generate APE (aligned) and RPE (unaligned) metrics and plots:

```bash
chmod +x scripts/eval_evo_ape_rpe.sh
./scripts/eval_evo_ape_rpe.sh \
  /path/to/kitti/poses/00.txt \
  results/kitti_00/00_ros2_poses_kitti.txt \
  results/kitti_00
```

*(Optional, no ROS required)* To run the offline Open3D ICP voxel-size ablation:
```bash
python3 scripts/ablate_icp_kitti.py \
  --velodyne-dir /path/to/kitti/sequences/00/velodyne \
  --voxel-a 0.3 \
  --voxel-b 0.8 \
  --out-a results/part6_ape/icp_voxel_0p3.txt \
  --out-b results/part6_ape/icp_voxel_0p8.txt
```

---

## Repository Structure

```text
combo8-genz-icp-point-lio/
├── README.md
├── .gitignore
├── docs/
│   ├── part2_genz_icp.md
│   └── part2_point_lio.md
├── configs/
│   ├── genz_icp_kitti00.yaml
│   └── part6_ape_ablation.yaml
├── scripts/
│   ├── run_genz_icp_kitti00.sh
│   ├── eval_evo_ape_rpe.sh
│   ├── kitti_rel_err.py
│   └── ablate_icp_kitti.py
├── results/
│   ├── kitti_00/
│   │   ├── 00_ros2_poses_kitti.txt
│   │   ├── genz_icp_00_ape.zip
│   │   ├── genz_icp_00_ape.png
│   │   ├── genz_icp_00_rpe.zip
│   │   └── genz_icp_00_rpe.png
│   └── part6_ape/
│       ├── base_ape.zip
│       ├── base_ape.png
│       ├── variant_ape.zip
│       └── variant_ape.png
└── logs/
    ├── environment.txt
    ├── build_and_run_log.md
    └── evo_summary.txt
```

---

## Limitations

1. Only **KITTI Sequence 00** was evaluated locally.
2. The experiments used the ROS 2 Humble integration rather than the full multi-sequence benchmark suite reported in the paper.
3. Frame-to-frame RPE (`1.2164 m`) was initially computed with `-a` (Umeyama alignment) and must be re-checked without `-a` alongside line-count verification (`wc -l`).
4. Point-LIO was evaluated via literature analysis only (Part 2 & Part 4 comparison) rather than a local ROS 2 run.
5. Runtime and memory consumption under WSL2 were not formally profiled.

---

For a visual overview of how the algorithm behaves across different environments, you can watch [my demo video](https://drive.google.com/file/d/1SagOO56QCHMd99PhCpbeuEoxXRxLYBIA/view?usp=drive_link) or [GenZ-ICP demo video](https://www.youtube.com/watch?v=CU6aAiTIO6Y).
