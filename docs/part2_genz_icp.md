# Part 2 Summary: GenZ-ICP

- **Paper:** **GenZ-ICP: Generalizable and Degeneracy-Robust LiDAR Odometry Using an Adaptive Weighting**
- **Upstream repository:** https://github.com/cocel-postech/genz-icp
- **Commit/SHA used for this summary:** `ba0e648f7f38d5fb266a6d48b2b0dd21dfe6778d`
- **Combination:** 8

## Rubric summary

| Field | Answer |
|---|---|
| **Problem addressed** | Pure LiDAR odometry degrades in geometrically degenerate environments, such as long corridors or tunnels, where point-to-plane constraints lack observability along the direction of motion. Without IMU aiding or an additional degeneracy strategy, this can produce drift or tracking failure. |
| **Method, in 4–6 steps** | 1. Preprocess and downsample each incoming 3D LiDAR scan. 2. Predict an initial 6-DoF pose prior using constant-velocity motion. 3. Establish correspondences between scan points and the local map. 4. Adaptively balance point-to-plane and point-to-point residuals according to geometric degeneracy and the optimization conditioning. 5. Solve the weighted ICP optimization to refine the scan pose. 6. Insert the registered scan points into the local map and output scan-rate odometry. |
| **Sensors and datasets** | **Sensor:** 3D LiDAR only; no IMU. **Datasets:** KITTI Odometry sequences `00–10`, Newer College, SubT-MRS, HILTI-Oxford, and Ground-Challenge benchmarks. |
| **Metric** | Relative translational error (`%`) on KITTI Odometry sequences `00–10` (Table III). Translation absolute pose error (APE) and relative pose error (RPE), in meters, evaluated with `evo` on the other benchmarks (Tables V–VI). |
| **Main result** | GenZ-ICP reports **0.51% average relative translational error** on KITTI Odometry sequences `00–10` (Table III). This result demonstrates strong corridor-degeneracy resilience without loop closure or IMU integration. |
| **One limitation** | Because the method is LiDAR-only, it may be more vulnerable to aggressive high-rate rotations and to errors from motion distortion or incomplete scan deskewing. Long loops can also remain susceptible to drift without an additional loop-closure or inertial component. |

## Method interpretation

GenZ-ICP is a degeneracy-aware extension of ICP-based LiDAR odometry. It retains point-to-plane registration as the primary geometric constraint, but adds point-to-point constraints when the point-to-plane Jacobian is poorly constrained. The adaptive weighting is intended to preserve the strongest available observations while reducing the influence of directions in which the environment provides little or no information.

The result is a 6-DoF, scan-to-map odometry pipeline that is not limited to open or highly structured scenes: it can remain usable in structured, confined environments where a plane-only formulation may leave one or more motion directions underdetermined.

## Replication and evaluation notes

- The official KITTI metric in Table III is relative translational error reported as a percentage across 100–800 m subsequences.
- An `evo_ape` or `evo_rpe` value is a trajectory error in meters and is not numerically interchangeable with KITTI relative translational error.
- For the local KITTI sequence `00` run, the exported trajectory
  `results/kitti_00/00_ros2_poses_kitti.txt`
  achieved:
  - APE RMSE: `3.7713 m`
  - APE mean: `3.3667 m`
  - APE median: `3.0001 m`
  - APE maximum: `7.3321 m`
- Confirm RPE with `evo_rpe` **without** `-a`, and verify that the exported trajectory line count matches KITTI ground truth `00.txt`:

  ```bash
  wc -l results/kitti_00/00_ros2_poses_kitti.txt
  wc -l <KITTI_SEQUENCE_00_DIRECTORY>/00.txt
  ```