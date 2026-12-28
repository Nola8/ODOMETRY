# Part 2 Summary: Point-LIO

- **Paper:** D. He, W. Xu, N. Chen, F. Kong, C. Yuan, and F. Zhang, *"Point-LIO: Robust High-Bandwidth Light Detection and Ranging Inertial Odometry,"* *Advanced Intelligent Systems*, 2023, 5, 2200459.
- **DOI:** `10.1002/aisy.202200459`
- **Upstream Repository:** `https://github.com/hku-mars/Point-LIO` (ROS 2 port: `dfloreaa/point_lio_ros2`)
- **Commit SHA (fill before tag):** `<COMMIT_SHA>`

## Rubric Table

| Field | Answer |
| :--- | :--- |
| **Problem addressed** | Frame-based LiDAR-inertial odometry (LIO) accumulates points over a scan window, causing in-frame motion distortion, latency, limited odometry bandwidth, and drift or divergence under severe vibration, aggressive maneuvers, or IMU saturation. |
| **Method, in 4 to 6 steps** | 1. Sort incoming LiDAR points and IMU measurements by their true sampling timestamps (or consume them sequentially as received).<br>2. Propagate the 24-DoF on-manifold state ($SO(3) \times \mathbb{R}^{21}$) and covariance using a first-order stochastic process-augmented kinematic model.<br>3. For a LiDAR point, project it into the global frame and query the `ikd-Tree` map for nearest neighbors to fit a local plane; if valid, compute the 1D plane residual and update the EKF, then merge the point into the map.<br>4. For an IMU measurement, run per-channel saturation checks and discard saturated channels without updating.<br>5. Treat unsaturated IMU channels as linear system outputs (rather than control inputs) to compute residuals and run a non-iterated EKF state/covariance update.<br>6. Feed the updated pose and covariance into the next propagation step to output odometry at ~4–8 kHz. |
| **Sensors and datasets** | **Sensors:** 3D LiDAR (Livox Avia solid-state in custom suite; Livox Horizon, Velodyne HDL-32E, and VLP-16 in public benchmarks) and IMU (e.g., BMI088 built-in IMU; Vicon markers/FPV camera used for ground truth and visualization). **Datasets:** Custom suites (`Park`, `Square`, `Corridor`, `Odo`, `Satu-1`, `Satu-2`, racing drone, self-rotating UAV) and 12 public sequences from `lili` (LILI-OM), `utbm`, `ulhk`, and `liosam` (LIO-SAM). |
| **Metric** | Odometry output rate (Hz) and bandwidth (Hz); end-to-end drift (m); rotation and translation RMSE (° and m) against Vicon/ground truth; and per-scan processing time (ms). |
| **Main result, with its table and page** | Achieves 4–8 kHz output (mean 6,955 Hz, >150 Hz bandwidth vs. 200 Hz / 100 Hz for FAST-LIO2 in Table 2, p. 12 of 20), lower drift on `Park` (0.080 m vs. 1.242 m for FAST-LIO2 in Table 1, p. 11 of 20), comparable/real-time per-scan runtime (32.94 ms on `Park`, 1.69 ms on `Odo` in Table 4, p. 16 of 20), best RMSE in 4/5 public sequences (Table 5, p. 17 of 20), lowest drift in 5/7 public sequences (Table 6, p. 17 of 20), and competitive total runtime (avg. 20.27 ms in Table 7, p. 17 of 20). |
| **One limitation the authors state** | If the initial angular velocity at startup already exceeds the IMU measuring range (e.g., $37.68\text{ rad s}^{-1}$ vs. $35\text{ rad s}^{-1}$), Point-LIO fails due to large initial state/map bias, and fixed untuned parameters can degrade long-trajectory drift (e.g., 28.64 m on `lili_8`). |

## Key Benchmark Tables (Reference)

- **Table 1 (p. 11):** Odometry drift (`Park`: 0.080 m vs. 1.242 m FAST-LIO2; `Square`: 0.039 m; `Corridor`: 0.047 m).
- **Table 2 (p. 12):** Output rate (`6,955 Hz` avg vs. `200 Hz`) and bandwidth (`>150 Hz` vs. `100 Hz`).
- **Table 4 (p. 16):** Per-scan runtime on Intel i7-8550U (`Park`: 32.94 ms; `Odo`: 1.69 ms; `Satu-1`: 1.92 ms; `Satu-2`: 2.38 ms).
- **Table 5 (p. 17):** Public RMSE (`utbm_8`: 23.77 m; `utbm_9`: 26.35 m; `utbm_10`: 15.70 m; `ulhk_4`: 2.17 m; `liosam_1`: 5.24 m).
- **Table 6 (p. 17):** Public end-to-end drift (`lili_6`: <0.1 m; `lili_7`: <0.1 m; `lili_8`: 28.64 m; `ulhk_5`: <0.1 m; `ulhk_6`: 2.30 m; `liosam_2`: <0.1 m; `liosam_3`: 7.85 m).
- **Table 7 (p. 17):** Public average total processing time (`20.27 ms` vs. `20.19 ms` for FAST-LIO2).