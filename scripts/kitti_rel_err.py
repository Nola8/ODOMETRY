import sys
import numpy as np

def load_kitti_poses(path):
    poses = []
    with open(path, "r") as f:
        for line in f:
            vals = [float(x) for x in line.strip().split()]
            if len(vals) == 12:
                T = np.eye(4)
                T[:3, :] = np.array(vals).reshape(3, 4)
                poses.append(T)
    return poses

def trajectory_distances(poses):
    dists = [0.0]
    for i in range(1, len(poses)):
        delta = poses[i - 1][:3, 3] - poses[i][:3, 3]
        dists.append(dists[-1] + np.linalg.norm(delta))
    return np.array(dists)

def last_frame_from_segment_length(dists, first_frame, length):
    target = dists[first_frame] + length
    for i in range(first_frame, len(dists)):
        if dists[i] > target:
            return i
    return -1

def kitti_trans_error_pct(gt_poses, est_poses, step_size=10):
    lengths = [100, 200, 300, 400, 500, 600, 700, 800]
    dists = trajectory_distances(gt_poses)
    errs = []
    n = min(len(gt_poses), len(est_poses))
    for i in range(0, n, step_size):
        for length in lengths:
            j = last_frame_from_segment_length(dists[:n], i, length)
            if j == -1:
                continue
            gt_rel = np.linalg.inv(gt_poses[i]) @ gt_poses[j]
            est_rel = np.linalg.inv(est_poses[i]) @ est_poses[j]
            err_mat = np.linalg.inv(est_rel) @ gt_rel
            t_err = np.linalg.norm(err_mat[:3, 3])
            errs.append(t_err / length)
    return (np.mean(errs) * 100.0) if errs else float("nan")

if __name__ == "__main__":
    gt = load_kitti_poses(sys.argv[1])
    est = load_kitti_poses(sys.argv[2])
    pct = kitti_trans_error_pct(gt, est)
    print(f"Frames evaluated: {min(len(gt), len(est))}")
    print(f"KITTI Relative Translational Error (%): {pct:.4f}%")
    print(f"GenZ-ICP Paper Table III (Seq. 00-10 avg): 0.51%")
    print(f"Difference (Yours - Paper): {pct - 0.51:+.4f} percentage points")
